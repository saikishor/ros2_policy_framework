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

#include "policy_framework_mjlab/twist_command_term.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "pluginlib/class_list_macros.hpp"

namespace policy_framework_mjlab
{

namespace
{
const std::array<std::string, 6> kComponents{{
  "linear.x", "linear.y", "linear.z", "angular.x", "angular.y", "angular.z"}};
}  // namespace

size_t TwistCommandTerm::configure_command(
  const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo &)
{
  logger_ = ctx.node->get_logger().get_child(ctx.name);
  malformed_ = false;
  const auto names = policy_framework::get_parameter<std::vector<std::string>>(
    ctx, "components", {"linear.x", "linear.y", "angular.z"});
  if (names.empty()) {
    throw std::runtime_error(ctx.name + ".components is empty");
  }
  components_.clear();
  min_.clear();
  max_.clear();
  for (const auto & name : names) {
    const auto it = std::find(kComponents.begin(), kComponents.end(), name);
    if (it == kComponents.end()) {
      throw std::runtime_error(
              ctx.name + ".components: unknown Twist component '" + name +
              "' (linear.x/y/z, angular.x/y/z)");
    }
    components_.push_back(static_cast<size_t>(it - kComponents.begin()));
    const auto range =
      policy_framework::get_parameter<std::vector<double>>(ctx, "range." + name, {});
    if (range.empty()) {
      // No range: an infinite one, so that write_command() always clamps.
      min_.push_back(-std::numeric_limits<double>::infinity());
      max_.push_back(std::numeric_limits<double>::infinity());
    } else if (range.size() != 2 || !(range[0] <= range[1])) {
      throw std::runtime_error(
              ctx.name + ".range." + name + " must be [min, max] with min <= max");
    } else {
      min_.push_back(range[0]);
      max_.push_back(range[1]);
    }
  }

  // A range of a component the term does not write is a typo that would leave the intended
  // component unbounded. Undeclared parameters are only seen among the overrides.
  const auto prefix = ctx.name + ".range.";
  for (const auto & [param, value] :
    ctx.node->get_node_parameters_interface()->get_parameter_overrides())
  {
    if (param.rfind(prefix, 0) != 0) {continue;}
    const auto name = param.substr(prefix.size());
    if (std::find(names.begin(), names.end(), name) == names.end()) {
      throw std::runtime_error(
              ctx.name + ".range." + name + ": " + name + " is not among the components");
    }
  }
  return components_.size();
}

namespace
{
std::array<double, 6> components_of(const geometry_msgs::msg::Twist & msg)
{
  return {{msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z}};
}
}  // namespace

bool TwistCommandTerm::usable(const geometry_msgs::msg::Twist & msg)
{
  // std::clamp keeps a NaN: it would make the observation and the policy output non-finite.
  const auto twist = components_of(msg);
  const bool malformed = !std::all_of(
    components_.begin(), components_.end(), [&](size_t c) {return std::isfinite(twist[c]);});
  if (malformed != malformed_) {
    // Edge triggered: usable() sees the same latest message again on every cycle.
    RCLCPP_WARN_EXPRESSION(
      logger_, malformed, "Velocity command has a non-finite component, using zero");
    RCLCPP_INFO_EXPRESSION(logger_, !malformed, "Velocity command is valid again");
    malformed_ = malformed;
  }
  return !malformed;
}

void TwistCommandTerm::write_command(
  const geometry_msgs::msg::Twist & msg, const policy_framework::DataStore &, float * out)
{
  const auto twist = components_of(msg);
  for (size_t i = 0; i < components_.size(); ++i) {
    out[i] = static_cast<float>(std::clamp(twist[components_[i]], min_[i], max_[i]));
  }
}

void TwistCommandTerm::write_neutral(const policy_framework::DataStore &, float * out)
{
  std::fill(out, out + components_.size(), 0.0F);
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::TwistCommandTerm, policy_framework::ObservationTerm)
