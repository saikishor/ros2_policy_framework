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

#include "policy_framework/hosts/policy_node.hpp"

#include <exception>
#include <memory>
#include <string>
#include <fmt/ranges.h>

#include "policy_framework/policy_node_parameters.hpp"

namespace policy_framework
{

PolicyNode::PolicyNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("policy_node", options)
{
}

PolicyNode::CallbackReturn PolicyNode::on_configure(const rclcpp_lifecycle::State &)
{
  // A fresh runner on every configure so that re-configuration reloads plugins and models.
  runner_ = std::make_unique<PolicyRunner>();
  try {
    const auto params = policy_node::ParamListener(shared_from_this()).get_params();
    update_rate_ = params.update_rate;
    runner_->configure(shared_from_this(), true, params.robot_description);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
    return CallbackReturn::FAILURE;
  }
  // Only a controller claims state interfaces: nothing tells which ones a pattern matches.
  if (!runner_->state_patterns().empty()) {
    RCLCPP_ERROR(
      get_logger(), "The safety checks' prefix_patterns need the controller: %s",
      fmt::format("{}", fmt::join(runner_->state_patterns(), " ")).c_str());
    return CallbackReturn::FAILURE;
  }
  const auto missing = runner_->unprovided_state();
  if (!missing.empty()) {
    RCLCPP_ERROR(
      get_logger(), "No input source provides: %s",
      fmt::format("{}", fmt::join(missing, " ")).c_str());
    return CallbackReturn::FAILURE;
  }
  return CallbackReturn::SUCCESS;
}

PolicyNode::CallbackReturn PolicyNode::on_activate(const rclcpp_lifecycle::State &)
{
  runner_->restart();
  observation_stamp_ = 0.0;
  timer_ = rclcpp::create_timer(
    this, get_clock(), rclcpp::Duration::from_seconds(1.0 / update_rate_), [this]() {update();});
  return CallbackReturn::SUCCESS;
}

PolicyNode::CallbackReturn PolicyNode::on_deactivate(const rclcpp_lifecycle::State &)
{
  timer_.reset();
  return CallbackReturn::SUCCESS;
}

PolicyNode::CallbackReturn PolicyNode::on_cleanup(const rclcpp_lifecycle::State &)
{
  runner_.reset();
  return CallbackReturn::SUCCESS;
}

void PolicyNode::update()
{
  const double t = now().seconds();
  runner_->read_sources(t);
  runner_->update_kinematics();
  // The last step's observation is as old as the fault: it would fail max_input_age at once.
  if (runner_->apply_safety_reset()) {observation_stamp_ = 0.0;}
  // The node does not own the hardware: every latched reaction stops the commands, until
  // reactivated or reset (~/reset_safety). Neutral commands keep the policy running.
  if (const auto r = runner_->update_safety(observation_stamp_, t);
    r && *r != FaultReaction::NEUTRAL_COMMANDS)
  {
    return;
  }
  const auto status = runner_->step();
  if (status == PolicyPipeline::Status::ERROR) {
    runner_->policy_failure("The policy step failed: " + runner_->pipeline().error());
    return;
  }
  if (status == PolicyPipeline::Status::OK) {
    observation_stamp_ = runner_->pipeline().observation_stamp();
    if (runner_->check_input_ages(t)) {return;}  // a stale input: not sent
    runner_->write_executors();
  }
}

}  // namespace policy_framework
