// Copyright 2026 PAL Robotics S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "policy_framework_mjlab/mjlab_postprocessor.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
#include <fmt/format.h>

#include "policy_framework_mjlab/mjlab_postprocessor_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "policy_framework_mjlab/metadata.hpp"

using policy_framework::DataStore;

namespace policy_framework_mjlab
{

class GainsSender
{
public:
  GainsSender(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & target)
  : target_(target), logger_(node->get_logger()),
    client_(std::make_shared<rclcpp::AsyncParametersClient>(node, target)),
    timer_(node->create_wall_timer(std::chrono::milliseconds(500), [this]() {send();}))
  {
  }

  /// Real-time safe: replaces any request not sent yet.
  void request(const GainsRequest * r) {pending_.store(r);}

  /// Drop @p r if still pending; once it returns, @p r is no longer read (its owner may go).
  void cancel(const GainsRequest * r)
  {
    const std::lock_guard<std::mutex> lock(taking_);
    pending_.compare_exchange_strong(r, nullptr);
  }

  /// Shared sender for (@p node, @p target): one timer and one latest-wins slot per target.
  static std::shared_ptr<GainsSender> get(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & target)
  {
    static std::mutex mutex;
    static std::map<std::string, std::weak_ptr<GainsSender>> senders;
    const std::lock_guard<std::mutex> lock(mutex);
    auto & weak = senders[std::string(node->get_node_base_interface()->get_fully_qualified_name()) + "|" + target];
    auto sender = weak.lock();
    if (!sender) {
      sender = std::make_shared<GainsSender>(node, target);
      weak = sender;
    }
    return sender;
  }

private:
  void send()
  {
    if (!pending_.load()) {return;}
    if (!client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        logger_, steady_clock_, 5000, "Waiting for %s parameter services to set the gains",
        target_.c_str());
      return;
    }
    std::vector<rclcpp::Parameter> gains;
    std::string policy;
    {
      // With cancel(): the request's owner cannot destroy it while it is copied.
      const std::lock_guard<std::mutex> lock(taking_);
      const auto * r = pending_.exchange(nullptr);
      if (!r) {return;}
      gains = r->gains;
      policy = r->policy;
    }
    client_->set_parameters(
      gains,
      [this, gains, policy](
        std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
        const auto results = f.get();
        size_t failed = 0;
        for (size_t i = 0; i < results.size(); ++i) {
          if (!results[i].successful) {
            ++failed;
            RCLCPP_ERROR(
              logger_, "[%s] Failed to set %s: %s", policy.c_str(), gains[i].get_name().c_str(),
              results[i].reason.c_str());
          }
        }
        RCLCPP_INFO(
          logger_, "[%s] Sent %zu gains to %s (%zu failed)", policy.c_str(), results.size(),
          target_.c_str(), failed);
      });
  }

  std::string target_;
  rclcpp::Logger logger_;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
  rclcpp::AsyncParametersClient::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::atomic<const GainsRequest *> pending_{nullptr};
  std::mutex taking_;  ///< Non real-time: send() and cancel() only, never request().
};

std::vector<rclcpp::Parameter> make_gain_parameters(
  const std::vector<std::string> & joints, const std::vector<double> & stiffness,
  const std::vector<double> & damping)
{
  if (joints.empty() || stiffness.size() != joints.size() || damping.size() != joints.size()) {
    throw std::invalid_argument(
            fmt::format(
              "Expected one stiffness and damping per actuated joint ({}), got {} and {}",
              joints.size(), stiffness.size(), damping.size()));
  }
  std::vector<rclcpp::Parameter> params;
  for (size_t i = 0; i < joints.size(); ++i) {
    params.emplace_back("gains." + joints[i] + ".p", stiffness[i]);
    params.emplace_back("gains." + joints[i] + ".d", damping[i]);
  }
  return params;
}

void MjlabPostprocessor::configure(
  const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo & model,
  DataStore & commands)
{
  const auto & md = model.metadata;
  const auto [joints, defaults] = policy_framework_mjlab::joints(md);
  scale_ = parse_doubles(require(md, "action_scale"));
  const auto params = mjlab_postprocessor::ParamListener(ctx.node, ctx.name).get_params();
  const auto & excluded = params.excluded_joints;

  std::vector<std::string> actuated;  // joints the actions drive, in action order
  std::vector<std::string> gain_joints;  // joints the metadata gains are given for, in order
  std::vector<double> gain_defaults;
  offset_.clear();
  if (md.count("action_joint_names")) {
    if (!params.held_joints.empty()) {
      throw std::runtime_error("held_joints: not supported with action_joint_names metadata");
    }
    // pal_mjlab exports name their action joints, and usually their offsets.
    auto action = policy_framework_mjlab::joints(md, "action_joint_names");
    actuated = std::move(action.names);
    offset_ = md.count("action_offset") ?
      parse_doubles(md.at("action_offset")) : std::move(action.defaults);
    gain_joints = actuated;
  } else {
    for (size_t i = 0; i < joints.size(); ++i) {
      if (std::find(excluded.begin(), excluded.end(), joints[i]) == excluded.end()) {
        gain_joints.push_back(joints[i]);
        gain_defaults.push_back(defaults[i]);
      }
    }
    const auto & held = params.held_joints;
    for (const auto & j : held) {
      if (std::find(gain_joints.begin(), gain_joints.end(), j) == gain_joints.end()) {
        throw std::runtime_error(
                fmt::format("held_joints: '{}' is not a non-excluded metadata joint", j));
      }
    }
    // Held joints were actuated in training (they have gains) but have no action: the policy
    // drives the others.
    for (size_t i = 0; i < gain_joints.size(); ++i) {
      if (std::find(held.begin(), held.end(), gain_joints[i]) == held.end()) {
        actuated.push_back(gain_joints[i]);
        offset_.push_back(gain_defaults[i]);
      }
    }
  }
  const auto actions = model.outputs.find("actions");
  if (actions == model.outputs.end()) {
    throw std::runtime_error("Model has no 'actions' output");
  }
  if (actuated.size() != actions->second.data.size() || scale_.size() != actuated.size() ||
    offset_.size() != actuated.size())
  {
    throw std::runtime_error(
            fmt::format(
              "Model has {} actions and {} action scales but {} actuated joints; set "
              "'excluded_joints' to the joints the policy does not drive",
              actions->second.data.size(), scale_.size(), actuated.size()));
  }
  for (const auto & j : params.uncommanded_joints) {
    if (std::find(actuated.begin(), actuated.end(), j) == actuated.end()) {
      throw std::runtime_error(
              fmt::format("uncommanded_joints: '{}' is not an actuated joint of the policy", j));
    }
  }
  // Uncommanded joints keep their place in the actions (the policy was trained with them) but
  // get no command entry, so that no executor claims or sends anything for them.
  action_idx_.clear();
  for (size_t i = 0; i < actuated.size(); ++i) {
    const auto & u = params.uncommanded_joints;
    if (std::find(u.begin(), u.end(), actuated[i]) == u.end()) {action_idx_.push_back(i);}
  }
  // Commanded joints, as indices into gain_joints: the driven ones, then the held ones.
  std::vector<size_t> commanded;
  const auto gain_index = [&gain_joints](const std::string & j) {
      return static_cast<size_t>(
        std::find(gain_joints.begin(), gain_joints.end(), j) - gain_joints.begin());
    };
  for (const auto i : action_idx_) {commanded.push_back(gain_index(actuated[i]));}
  for (const auto & j : params.held_joints) {commanded.push_back(gain_index(j));}
  position_idx_.clear();
  velocity_idx_.clear();
  held_position_idx_.clear();
  held_positions_.clear();
  for (size_t k = 0; k < commanded.size(); ++k) {
    const auto & name = gain_joints[commanded[k]];
    const auto idx = commands.add(name + "/" + params.position_interface);
    if (k < action_idx_.size()) {
      position_idx_.push_back(idx);
    } else {
      held_position_idx_.push_back(idx);
      held_positions_.push_back(gain_defaults[commanded[k]]);
    }
    if (!params.velocity_interface.empty()) {
      velocity_idx_.push_back(commands.add(name + "/" + params.velocity_interface));
    }
  }
  const auto stiffness = md.count("joint_stiffness") ?
    parse_doubles(md.at("joint_stiffness")) : std::vector<double>{};
  const auto damping = md.count("joint_damping") ?
    parse_doubles(md.at("joint_damping")) : std::vector<double>{};
  std::vector<rclcpp::Parameter> gain_parameters;
  std::string gains_error;  // why the metadata gains are unusable, empty when they are fine
  try {
    // Validated on every joint with gains, then sent for the commanded ones only.
    make_gain_parameters(gain_joints, stiffness, damping);
    std::vector<std::string> names;
    std::vector<double> kp, kd;
    for (const auto i : commanded) {
      names.push_back(gain_joints[i]);
      kp.push_back(stiffness[i]);
      kd.push_back(damping[i]);
    }
    gain_parameters = make_gain_parameters(names, kp, kd);
  } catch (const std::invalid_argument & e) {
    gains_error = e.what();
  }
  gain_idx_.clear();
  gain_values_.clear();
  if (params.gains_as_commands) {
    if (!gains_error.empty()) {
      throw std::runtime_error(
              fmt::format("gains_as_commands: model metadata gains: {}", gains_error));
    }
    for (const auto i : commanded) {
      gain_idx_.push_back(commands.add(gain_joints[i] + "/stiffness"));
      gain_values_.push_back(stiffness[i]);
      gain_idx_.push_back(commands.add(gain_joints[i] + "/damping"));
      gain_values_.push_back(damping[i]);
    }
  }

  if (gains_sender_) {gains_sender_->cancel(&gains_request_);}
  gains_sender_.reset();
  gains_request_ = GainsRequest{ctx.name, gain_parameters};
  if (params.gains_controller.empty()) {
    return;
  }
  if (!gains_error.empty()) {
    // Same as the reference deployer: run the policy, leave the controller gains untouched.
    RCLCPP_ERROR(
      ctx.node->get_logger().get_child(ctx.name), "Not sending gains to %s: %s",
      params.gains_controller.c_str(), gains_error.c_str());
    return;
  }
  gains_sender_ = GainsSender::get(ctx.node, params.gains_controller);
}

MjlabPostprocessor::~MjlabPostprocessor()
{
  // The sender may outlive this policy (shared with others): never leave it our request.
  if (gains_sender_) {gains_sender_->cancel(&gains_request_);}
}

void MjlabPostprocessor::activate()
{
  if (gains_sender_) {gains_sender_->request(&gains_request_);}
}

void MjlabPostprocessor::initial_commands(DataStore & commands)
{
  for (size_t i = 0; i < gain_idx_.size(); ++i) {commands.set(gain_idx_[i], gain_values_[i], 0.0);}
}

bool MjlabPostprocessor::compute(
  const policy_framework::TensorMap & outputs, double stamp, DataStore & commands)
{
  const auto & a = outputs.at("actions").data;
  for (size_t k = 0; k < position_idx_.size(); ++k) {
    const auto i = action_idx_[k];
    commands.set(position_idx_[k], scale_[i] * a[i] + offset_[i], stamp);
  }
  for (size_t k = 0; k < held_position_idx_.size(); ++k) {
    commands.set(held_position_idx_[k], held_positions_[k], stamp);
  }
  for (const auto i : velocity_idx_) {commands.set(i, 0.0, stamp);}
  for (size_t i = 0; i < gain_idx_.size(); ++i) {commands.set(gain_idx_[i], gain_values_[i], stamp);}
  return true;
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::MjlabPostprocessor, policy_framework::Postprocessor)
