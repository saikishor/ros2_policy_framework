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

#include "policy_framework_mjlab/pose_command_term.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace policy_framework_mjlab
{

PoseCommandTerm::Values PoseCommandTerm::values(const geometry_msgs::msg::PoseStamped & msg) const
{
  const auto & p = msg.pose.position;
  const auto & q = msg.pose.orientation;
  return {{p.x, p.y, p.z, q.w, q.x, q.y, q.z}};
}

}  // namespace policy_framework_mjlab

PLUGINLIB_EXPORT_CLASS(policy_framework_mjlab::PoseCommandTerm, policy_framework::ObservationTerm)
