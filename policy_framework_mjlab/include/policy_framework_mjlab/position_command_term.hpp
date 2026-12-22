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

#ifndef POLICY_FRAMEWORK_MJLAB__POSITION_COMMAND_TERM_HPP_
#define POLICY_FRAMEWORK_MJLAB__POSITION_COMMAND_TERM_HPP_

#include "geometry_msgs/msg/point_stamped.hpp"
#include "policy_framework_mjlab/stamped_command_term.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief `policy_framework_mjlab/PositionCommandTerm`: the position [x, y, z] (or those of
 * them in `components`) of a geometry_msgs/PointStamped topic (default `position`) as a user
 * command, e.g. a goal position, selected with `<policy>.terms.<term>.type`.
 *
 * See StampedCommandTerm for the parameters and when the neutral position (given, or where
 * the controlled link was) is used.
 */
class PositionCommandTerm : public StampedCommandTerm<geometry_msgs::msg::PointStamped, 3>
{
public:
  PositionCommandTerm() : StampedCommandTerm("position") {}

protected:
  Values values(const geometry_msgs::msg::PointStamped & msg) const override;
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__POSITION_COMMAND_TERM_HPP_
