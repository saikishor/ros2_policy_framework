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

#ifndef POLICY_FRAMEWORK_TERMS__QUATERNION_COMMAND_TERM_HPP_
#define POLICY_FRAMEWORK_TERMS__QUATERNION_COMMAND_TERM_HPP_

#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "policy_framework_terms/stamped_command_term.hpp"

namespace policy_framework_terms
{

/**
 * @brief `policy_framework_terms/QuaternionCommandTerm`: the orientation of a
 *        geometry_msgs/QuaternionStamped topic (default `orientation`) as a user command, e.g. a
 *        goal orientation, selected with `<policy>.terms.<term>.type`.
 *
 * Written normalized as [w, x, y, z], the order of mjlab, unless `components` is set, e.g. to
 * [x, y, z, w], the order of the message; all four must be listed. `neutral` is in the order
 * written too. The sign is kept as received (q and -q are the same rotation), see
 * StampedCommandTerm for a message in another frame.
 *
 * See StampedCommandTerm for the parameters and when the neutral orientation (given,
 * or that of the controlled link) is used.
 */
class QuaternionCommandTerm : public StampedCommandTerm<geometry_msgs::msg::QuaternionStamped, 4>
{
public:
  QuaternionCommandTerm() : StampedCommandTerm("orientation") {}

protected:
  Values values(const geometry_msgs::msg::QuaternionStamped & msg) const override;
};

}  // namespace policy_framework_terms

#endif  // POLICY_FRAMEWORK_TERMS__QUATERNION_COMMAND_TERM_HPP_
