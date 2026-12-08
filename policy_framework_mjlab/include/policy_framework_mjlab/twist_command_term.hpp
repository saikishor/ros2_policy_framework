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

#ifndef POLICY_FRAMEWORK_MJLAB__TWIST_COMMAND_TERM_HPP_
#define POLICY_FRAMEWORK_MJLAB__TWIST_COMMAND_TERM_HPP_

#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "policy_framework/interfaces/observation_term.hpp"
#include "rclcpp/logger.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief Velocity command term of chosen geometry_msgs/Twist components, read directly from
 *        the topic without going through the state store: by default the mjlab velocity
 *        `command` (linear.x, linear.y, angular.z); e.g. a WBC's `ref_base_lin_vel_b` (linear
 *        x, y, z) and `ref_base_ang_vel_b` (angular x, y, z) from the same topic.
 *
 * A policy_framework::CommandTerm: parameters (under `<policy>.terms.<term>.`) `topic`
 * (default `cmd_vel`) and `timeout` (seconds, default 1.0, above zero); zero velocity is its
 * neutral command (no command, an old one, a closed CommandGate, a written component that is
 * not finite: logged once, and once when valid again). Stamped now: a Twist has no header. Also:
 * - `components`: the Twist components the term writes, in order, among `linear.x`,
 *   `linear.y`, `linear.z`, `angular.x`, `angular.y`, `angular.z` (default `linear.x`,
 *   `linear.y`, `angular.z`);
 * - `range.<component>`: `[min, max]` (min <= max) the component is clamped to, e.g. the
 *   velocity range the policy is trained with; a component without one is not clamped.
 *
 * configure() throws std::runtime_error on an unknown or empty `components`, an invalid range,
 * or a range of a component that is not in `components`.
 */
class TwistCommandTerm : public policy_framework::CommandTerm<geometry_msgs::msg::Twist>
{
public:
  TwistCommandTerm() : CommandTerm("cmd_vel", 1.0) {}

protected:
  /// @return Number of floats of the term: one per component.
  size_t configure_command(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo & model)
  override;
  /// @return false when a written component is not finite: the neutral (zero) command is used.
  ///         Logs a warning when that starts and an info when a valid command follows.
  bool usable(const geometry_msgs::msg::Twist & msg) override;
  void write_command(
    const geometry_msgs::msg::Twist & msg, const policy_framework::DataStore & state,
    float * out) override;
  void write_neutral(const policy_framework::DataStore & state, float * out) override;

private:
  /// Per written value: its component, as an index in [linear.x .. angular.z].
  std::vector<size_t> components_;
  /// Per written value: its range (infinite for none).
  std::vector<double> min_;
  std::vector<double> max_;
  rclcpp::Logger logger_ = rclcpp::get_logger("twist_command_term");
  bool malformed_ = false;  ///< The latest command checked had a non-finite component.
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__TWIST_COMMAND_TERM_HPP_
