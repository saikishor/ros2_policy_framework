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

#ifndef POLICY_FRAMEWORK_MJLAB__SCALAR_TERM_HPP_
#define POLICY_FRAMEWORK_MJLAB__SCALAR_TERM_HPP_

#include <atomic>
#include <limits>

#include "policy_framework/interfaces/observation_term.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief `policy_framework_mjlab/ScalarTerm`: a one-value observation term set by an operator,
 *        e.g. a carried payload mass, selected with `<policy>.terms.<term>.type`.
 *
 * Parameters (under `<policy>.terms.<term>.`):
 * - `value` (double, default NaN: unset): the value; `ros2 param set` changes it on the next
 *   cycle.
 * - `topic` (string, default empty: none): a std_msgs/Float64 topic that also sets it.
 *
 * Not ready until a finite value is set by either, so the policy does not run on a value nobody
 * chose. The latest of the two wins; a non-finite value is then refused (parameter) or ignored
 * (message), keeping the previous one, so a set term cannot be unset. No timeout: the value
 * holds until changed.
 *
 * @throws std::runtime_error in configure() on an infinite `value`.
 */
class ScalarTerm : public policy_framework::ObservationTerm
{
public:
  size_t configure(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo & model,
    policy_framework::DataStore & state) override;
  /// @return Whether a finite value was set, by the parameter or the topic.
  bool ready(const policy_framework::DataStore &) override;
  /// @return The current time: the value is generated now.
  double compute(
    const policy_framework::DataStore & state, const policy_framework::TensorMap & last_outputs,
    float * out) override;

private:
  std::atomic<double> value_{
    std::numeric_limits<double>::quiet_NaN()};  ///< Written by the callbacks, read in the control
                                                ///< cycle.
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__SCALAR_TERM_HPP_
