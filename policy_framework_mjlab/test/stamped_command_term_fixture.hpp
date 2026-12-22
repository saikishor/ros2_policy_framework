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

#ifndef STAMPED_COMMAND_TERM_FIXTURE_HPP_
#define STAMPED_COMMAND_TERM_FIXTURE_HPP_

#include <algorithm>
#include <chrono>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "pluginlib/class_loader.hpp"
#include "policy_framework/core/kinematics.hpp"
#include "policy_framework/interfaces/observation_term.hpp"
#include "rclcpp/rclcpp.hpp"

namespace policy_framework_mjlab_test
{

/// A term loaded by its plugin name, as a preprocessor does, with a publisher on its topic.
template <typename MsgT>
class StampedCommandTermFixture
{
public:
  /**
   * @param name Of the node and the topic, unique per test.
   * @param neutral The `neutral` parameter of the term.
   * @param target_frame The `target_frame` parameter of the term.
   * @param with_kinematics false: as with `kinematics.enabled` false.
   * @param components The `components` parameter of the term, not set by default.
   * @param controlled_frame The `controlled_frame` parameter of the term, "" as when not set.
   */
  StampedCommandTermFixture(
    const std::string & plugin, const std::string & name, const std::vector<double> & neutral,
    const std::string & target_frame = "base_link", bool with_kinematics = true,
    const std::optional<std::vector<std::string>> & components = std::nullopt,
    const std::string & controlled_frame = "")
  : node_(
      std::make_shared<rclcpp_lifecycle::LifecycleNode>(
        name, options(
                components, {{"p.terms.goal.topic", "/" + name},
                             {"p.terms.goal.neutral", neutral},
                             {"p.terms.goal.target_frame", target_frame},
                             {"p.terms.goal.controlled_frame", controlled_frame}}))),
    kinematics_(with_kinematics ? make_kinematics() : nullptr),
    term_(loader_.createSharedInstance(plugin)),
    dim_(term_->configure(
      {node_, "p.terms.goal", kinematics_}, policy_framework::ModelInfo{}, state_)),
    pub_node_(std::make_shared<rclcpp::Node>(name + "_pub")),
    pub_(pub_node_->create_publisher<MsgT>("/" + name, 10))
  {
    exec_.add_node(node_->get_node_base_interface());
  }

  size_t dim() const { return dim_; }
  void activate() { term_->activate(); }
  bool ready() { return term_->ready(state_); }
  bool user_command() const { return term_->user_command(); }
  double now() { return node_->now().seconds(); }
  double receive_time() { return term_->receive_time(); }

  /// Update the kinematics with the joint j1 at @p j1 (rad) and the others at zero.
  void move_j1(double j1)
  {
    const auto & names = kinematics_->joint_names();
    Eigen::VectorXd q = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(names.size()));
    q[std::find(names.begin(), names.end(), "j1") - names.begin()] = j1;
    kinematics_->update(q, Eigen::VectorXd::Zero(q.size()), 1.0);
  }

  /// Publish @p msg once and wait until the term received it, valid or not.
  void send(const MsgT & msg)
  {
    // Publishing before both ends know each other would lose the message.
    spin_until(
      [&]()
      {
        return pub_->get_subscription_count() > 0 &&
               node_->count_publishers(pub_->get_topic_name());
      });
    const double before = receive_time();
    pub_->publish(msg);
    spin_until([&]() { return receive_time() > before; });
  }

  /// @return The values written by compute(), whose stamp is then in `stamp`.
  std::vector<float> values()
  {
    std::vector<float> out(dim_, -9.0F);
    stamp = term_->compute(state_, policy_framework::TensorMap{}, out.data());
    return out;
  }

  double stamp = -1.0;

private:
  static rclcpp::NodeOptions options(
    const std::optional<std::vector<std::string>> & components,
    std::vector<rclcpp::Parameter> params)
  {
    if (components)
    {
      params.emplace_back("p.terms.goal.components", *components);
    }
    return rclcpp::NodeOptions().parameter_overrides(params);
  }

  static std::shared_ptr<policy_framework::Kinematics> make_kinematics()
  {
    std::ifstream f(TEST_URDF);
    std::stringstream urdf;
    urdf << f.rdbuf();
    return std::make_shared<policy_framework::Kinematics>(urdf.str());
  }

  /// Spin the term's node until @p done().
  /// @throws std::runtime_error after 5 s.
  template <typename Done>
  void spin_until(Done done)
  {
    for (int i = 0; i < 1000; ++i)
    {
      exec_.spin_some();
      if (done())
      {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    throw std::runtime_error("timed out waiting for the topic");
  }

  // First: it must outlive the term it loaded.
  pluginlib::ClassLoader<policy_framework::ObservationTerm> loader_{
    "policy_framework", "policy_framework::ObservationTerm"};
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<policy_framework::Kinematics> kinematics_;
  policy_framework::DataStore state_;
  std::shared_ptr<policy_framework::ObservationTerm> term_;
  size_t dim_;
  rclcpp::Node::SharedPtr pub_node_;
  typename rclcpp::Publisher<MsgT>::SharedPtr pub_;
  rclcpp::executors::SingleThreadedExecutor exec_;
};

}  // namespace policy_framework_mjlab_test

#endif  // STAMPED_COMMAND_TERM_FIXTURE_HPP_
