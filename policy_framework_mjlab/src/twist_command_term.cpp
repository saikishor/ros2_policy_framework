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
  const auto names = policy_framework::get_parameter<std::vector<std::string>>(
    ctx, "components", {"linear.x", "linear.y", "angular.z"});
  if (names.empty()) {
    throw std::runtime_error(ctx.name + ".components is empty");
  }
  components_.clear();
  for (const auto & name : names) {
    const auto it = std::find(kComponents.begin(), kComponents.end(), name);
    if (it == kComponents.end()) {
      throw std::runtime_error(
              ctx.name + ".components: unknown Twist component '" + name +
              "' (linear.x/y/z, angular.x/y/z)");
    }
    components_.push_back(static_cast<size_t>(it - kComponents.begin()));
  }

  max_ = policy_framework::get_parameter<std::vector<double>>(ctx, "max", {});
  if (!max_.empty() && max_.size() != components_.size()) {
    throw std::runtime_error(ctx.name + ".max must be empty or have one bound per component");
  }
  if (std::any_of(max_.begin(), max_.end(), [](double m) {return !(m >= 0.0);})) {
    throw std::runtime_error(ctx.name + ".max must not be negative");
  }
  // No bound: an infinite one, so that write_command() always clamps.
  if (max_.empty()) {max_.assign(components_.size(), std::numeric_limits<double>::infinity());}
  return components_.size();
}

void TwistCommandTerm::write_command(
  const geometry_msgs::msg::Twist & msg, const policy_framework::DataStore &, float * out)
{
  const std::array<double, 6> twist{{
    msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z}};
  for (size_t i = 0; i < components_.size(); ++i) {
    out[i] = static_cast<float>(std::clamp(twist[components_[i]], -max_[i], max_[i]));
  }
}

void TwistCommandTerm::write_neutral(const policy_framework::DataStore &, float * out)
{
  std::fill(out, out + components_.size(), 0.0F);
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::TwistCommandTerm, policy_framework::ObservationTerm)
