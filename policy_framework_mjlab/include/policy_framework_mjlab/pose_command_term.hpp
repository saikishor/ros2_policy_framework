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

#ifndef POLICY_FRAMEWORK_MJLAB__POSE_COMMAND_TERM_HPP_
#define POLICY_FRAMEWORK_MJLAB__POSE_COMMAND_TERM_HPP_

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "policy_framework_mjlab/stamped_command_term.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief `policy_framework_mjlab/PoseCommandTerm`: the pose of a geometry_msgs/PoseStamped topic
 *        (default `pose`) as a user command, e.g. a goal pose, selected with
 *        `<policy>.terms.<term>.type`.
 *
 * Written as the position then the orientation, [x, y, z, qw, qx, qy, qz], unless `components`
 * lists another order or only some of them, e.g. [x, y, z] to ignore the orientation (all four
 * values of the quaternion or none). The quaternion is normalized and its sign kept, as
 * QuaternionCommandTerm does. `neutral` is in the order written too. A pose with an invalid
 * position or orientation is replaced by the neutral one as a whole, unless the invalid one is not
 * written.
 *
 * See StampedCommandTerm for the parameters and when the neutral pose (given, or that of the
 * controlled link) is used.
 */
class PoseCommandTerm : public StampedCommandTerm<geometry_msgs::msg::PoseStamped, 7>
{
public:
  PoseCommandTerm() : StampedCommandTerm("pose") {}

protected:
  Values values(const geometry_msgs::msg::PoseStamped & msg) const override;
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__POSE_COMMAND_TERM_HPP_
