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

#include "policy_framework_mjlab/scalar_term.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"

namespace policy_framework_mjlab
{

size_t ScalarTerm::configure(
  const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo &,
  policy_framework::DataStore &)
{
  const auto full = ctx.name + ".value";
  // NaN: unset, the term is not ready until the operator sets a value (no silent default).
  const double value =
    policy_framework::get_parameter<double>(ctx, "value", std::numeric_limits<double>::quiet_NaN());
  if (std::isinf(value))
  {
    throw std::runtime_error(full + " must be finite or NaN (unset)");
  }
  value_ = value;
  clock_ = ctx.node->get_clock();
  auto logger = ctx.node->get_logger().get_child(ctx.name);
  // Applied on the next cycle, not latched at activation: e.g. a box picked up while walking.
  param_callback_ = ctx.node->add_on_set_parameters_callback(
    [this, full, logger](const std::vector<rclcpp::Parameter> & ps)
    {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & p : ps)
      {
        if (p.get_name() != full || p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
        {
          continue;
        }
        if (!std::isfinite(p.as_double()))
        {
          result.successful = false;
          result.reason = full + " must be finite";
          return result;
        }
        value_ = p.as_double();
        RCLCPP_INFO(logger, "%s = %f", full.c_str(), p.as_double());
      }
      return result;
    });
  const auto topic = policy_framework::get_parameter<std::string>(ctx, "topic", "");
  if (!topic.empty())
  {
    sub_ = ctx.node->create_subscription<std_msgs::msg::Float64>(
      topic, rclcpp::QoS(1),
      [this, logger, topic](const std_msgs::msg::Float64 & msg)
      {
        if (!std::isfinite(msg.data))
        {
          RCLCPP_WARN(logger, "Ignored a non-finite value on %s", topic.c_str());
          return;
        }
        value_ = msg.data;
      });
  }
  RCLCPP_INFO(
    logger, "%s: %f%s", full.c_str(), value,
    topic.empty() ? "" : (", also set by " + topic).c_str());
  return 1;
}

bool ScalarTerm::ready(const policy_framework::DataStore &) { return std::isfinite(value_.load()); }

double ScalarTerm::compute(
  const policy_framework::DataStore &, const policy_framework::TensorMap &, float * out)
{
  out[0] = static_cast<float>(value_.load());
  return clock_->now().seconds();
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::ScalarTerm, policy_framework::ObservationTerm)
