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

#include <fmt/format.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "metadata.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "policy_framework_mjlab/mjlab_postprocessor_parameters.hpp"

using policy_framework::DataStore;

namespace policy_framework_mjlab
{

class GainsSender
{
public:
  GainsSender(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & target)
  : target_(target),
    logger_(node->get_logger()),
    client_(std::make_shared<rclcpp::AsyncParametersClient>(node, target)),
    timer_(node->create_wall_timer(std::chrono::milliseconds(500), [this]() { send(); }))
  {
  }

  /// Real-time safe: replaces any request not sent yet.
  void request(const GainsRequest * r) { pending_.store(r); }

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
    auto & weak = senders
      [std::string(node->get_node_base_interface()->get_fully_qualified_name()) + "|" + target];
    auto sender = weak.lock();
    if (!sender)
    {
      sender = std::make_shared<GainsSender>(node, target);
      weak = sender;
    }
    return sender;
  }

private:
  void send()
  {
    if (!pending_.load())
    {
      return;
    }
    if (!client_->service_is_ready())
    {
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
      if (!r)
      {
        return;
      }
      gains = r->gains;
      policy = r->policy;
    }
    client_->set_parameters(
      gains,
      [this, gains,
       policy](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f)
      {
        const auto results = f.get();
        size_t failed = 0;
        for (size_t i = 0; i < results.size(); ++i)
        {
          if (!results[i].successful)
          {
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
  if (joints.empty() || stiffness.size() != joints.size() || damping.size() != joints.size())
  {
    throw std::invalid_argument(
      fmt::format(
        "Expected one stiffness and damping per actuated joint ({}), got {} and {}", joints.size(),
        stiffness.size(), damping.size()));
  }
  std::vector<rclcpp::Parameter> params;
  for (size_t i = 0; i < joints.size(); ++i)
  {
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

  const auto actions = model.outputs.find("actions");
  if (actions == model.outputs.end())
  {
    throw std::runtime_error("Model has no 'actions' output");
  }
  const auto n_actions = actions->second.data.size();
  const auto & uncommanded = params.uncommanded_joints;
  const auto contains = [](const std::vector<std::string> & v, const std::string & x)
  { return std::find(v.begin(), v.end(), x) != v.end(); };

  std::vector<std::string> actuated;     // joints with an action, in action order
  std::vector<std::string> gain_joints;  // joints the metadata gains are given for, in order
  offset_.clear();
  if (md.count("action_joint_names"))
  {
    // pal_mjlab exports name their action joints, and usually their offsets.
    auto action = policy_framework_mjlab::joints(md, "action_joint_names");
    actuated = std::move(action.names);
    offset_ = md.count("action_offset") ? parse_doubles(md.at("action_offset"))
                                        : std::move(action.defaults);
    gain_joints = actuated;
  }
  else
  {
    for (const auto & j : joints)
    {
      if (!contains(excluded, j))
      {
        gain_joints.push_back(j);
      }
    }
    // Uncommanded joints may have no action: e.g. arms held by their PD in training (so they
    // have gains) under a legs-only policy. The action count tells which case it is; with
    // uncommanded joints both counts cannot match.
    const bool actionless =
      !uncommanded.empty() && n_actions + uncommanded.size() == gain_joints.size();
    for (size_t i = 0; i < joints.size(); ++i)
    {
      if (!contains(excluded, joints[i]) && !(actionless && contains(uncommanded, joints[i])))
      {
        actuated.push_back(joints[i]);
        offset_.push_back(defaults[i]);
      }
    }
  }
  for (const auto & j : uncommanded)
  {
    if (!contains(gain_joints, j))
    {
      throw std::runtime_error(
        fmt::format(
          "uncommanded_joints: '{}' is not a joint of the policy (not excluded, with gains)", j));
    }
  }
  if (
    actuated.size() != n_actions || scale_.size() != actuated.size() ||
    offset_.size() != actuated.size())
  {
    throw std::runtime_error(
      fmt::format(
        "Model has {} actions and {} action scales but {} actuated joints; set "
        "'excluded_joints' to the joints the policy does not drive, or "
        "'uncommanded_joints' to those it has gains for but does not drive",
        n_actions, scale_.size(), actuated.size()));
  }
  const auto zero_offsets = default_joint_pos_offsets(ctx, md, actuated);
  for (size_t i = 0; i < offset_.size(); ++i)
  {
    offset_[i] += zero_offsets[i];
  }
  // Uncommanded joints keep their place in the actions (the policy was trained with them) but
  // get no command entry, so that no executor claims or sends anything for them.
  action_idx_.clear();
  for (size_t i = 0; i < actuated.size(); ++i)
  {
    if (!contains(uncommanded, actuated[i]))
    {
      action_idx_.push_back(i);
    }
  }
  position_idx_.clear();
  velocity_idx_.clear();
  for (const auto i : action_idx_)
  {
    position_idx_.push_back(commands.add(actuated[i] + "/" + params.position_interface));
    if (!params.velocity_interface.empty())
    {
      velocity_idx_.push_back(commands.add(actuated[i] + "/" + params.velocity_interface));
    }
  }
  // Index in gain_joints of each commanded joint: in both cases they are the gain joints minus
  // the uncommanded ones, in the same order.
  std::vector<size_t> gain_of_command;
  for (size_t i = 0; i < gain_joints.size(); ++i)
  {
    if (!contains(uncommanded, gain_joints[i]))
    {
      gain_of_command.push_back(i);
    }
  }
  const auto stiffness =
    md.count("joint_stiffness") ? parse_doubles(md.at("joint_stiffness")) : std::vector<double>{};
  const auto damping =
    md.count("joint_damping") ? parse_doubles(md.at("joint_damping")) : std::vector<double>{};
  std::vector<rclcpp::Parameter> gain_parameters;
  std::string gains_error;  // why the metadata gains are unusable, empty when they are fine
  try
  {
    // Validated on every joint with gains, then sent for the commanded ones only.
    make_gain_parameters(gain_joints, stiffness, damping);
    std::vector<std::string> names;
    std::vector<double> kp, kd;
    for (const auto i : gain_of_command)
    {
      names.push_back(gain_joints[i]);
      kp.push_back(stiffness[i]);
      kd.push_back(damping[i]);
    }
    gain_parameters = make_gain_parameters(names, kp, kd);
  }
  catch (const std::invalid_argument & e)
  {
    gains_error = e.what();
  }
  gain_idx_.clear();
  gain_values_.clear();
  if (params.gains_as_commands)
  {
    if (!gains_error.empty())
    {
      throw std::runtime_error(
        fmt::format("gains_as_commands: model metadata gains: {}", gains_error));
    }
    for (const auto i : gain_of_command)
    {
      gain_idx_.push_back(commands.add(gain_joints[i] + "/stiffness"));
      gain_values_.push_back(stiffness[i]);
      gain_idx_.push_back(commands.add(gain_joints[i] + "/damping"));
      gain_values_.push_back(damping[i]);
    }
  }

  if (gains_sender_)
  {
    gains_sender_->cancel(&gains_request_);
  }
  gains_sender_.reset();
  gains_request_ = GainsRequest{ctx.name, gain_parameters};
  if (params.gains_controller.empty())
  {
    return;
  }
  if (!gains_error.empty())
  {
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
  if (gains_sender_)
  {
    gains_sender_->cancel(&gains_request_);
  }
}

void MjlabPostprocessor::activate()
{
  if (gains_sender_)
  {
    gains_sender_->request(&gains_request_);
  }
}

void MjlabPostprocessor::initial_commands(DataStore & commands)
{
  for (size_t i = 0; i < gain_idx_.size(); ++i)
  {
    commands.set(gain_idx_[i], gain_values_[i], 0.0);
  }
}

bool MjlabPostprocessor::compute(
  const policy_framework::TensorMap & outputs, double stamp, DataStore & commands)
{
  const auto & a = outputs.at("actions").data;
  for (size_t k = 0; k < position_idx_.size(); ++k)
  {
    const auto i = action_idx_[k];
    commands.set(position_idx_[k], scale_[i] * a[i] + offset_[i], stamp);
  }
  for (const auto i : velocity_idx_)
  {
    commands.set(i, 0.0, stamp);
  }
  for (size_t i = 0; i < gain_idx_.size(); ++i)
  {
    commands.set(gain_idx_[i], gain_values_[i], stamp);
  }
  return true;
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::MjlabPostprocessor, policy_framework::Postprocessor)
