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

#include "policy_framework_mjlab/position_term.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace policy_framework_mjlab
{

bool PositionTerm::convert(const geometry_msgs::msg::PointStamped & msg, Values & values) const
{
  values = {
    {static_cast<float>(msg.point.x), static_cast<float>(msg.point.y),
     static_cast<float>(msg.point.z)}};
  return true;
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::PositionTerm, policy_framework::ObservationTerm)
