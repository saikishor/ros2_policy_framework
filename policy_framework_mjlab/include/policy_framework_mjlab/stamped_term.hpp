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

#ifndef POLICY_FRAMEWORK_MJLAB__STAMPED_TERM_HPP_
#define POLICY_FRAMEWORK_MJLAB__STAMPED_TERM_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>

#include "policy_framework/interfaces/observation_term.hpp"
#include "rclcpp/rclcpp.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief Observation term of @p N values read from a stamped message, e.g. a goal position.
 *        A derived term only implements convert().
 *
 * Parameters (under `<policy>.terms.<term>.`): those of policy_framework::TopicTerm (`topic`,
 * `max_age`, `max_age_on_fault`).
 *
 * Not ready until a valid message arrives, so the policy does not run on a value nobody sent.
 * A message that convert() refuses, or with a value that is not finite as a float, is ignored
 * (logged once, and once when valid again): the last valid one is kept, with no timeout.
 * `max_age` is measured on the last message received, valid or not.
 *
 * The values are written as received: `header.frame_id` is neither checked nor transformed, so
 * the publisher must use the frame the policy was trained with.
 *
 * Not a user command: the value counts for the age of the observation, and the CommandGate
 * (`safety_entry`, NEUTRAL_COMMANDS) does not replace it. Derive from
 * policy_framework::CommandTerm for a value that must become neutral then.
 */
template <typename MsgT, size_t N>
class StampedTerm : public policy_framework::TopicTerm<MsgT>
{
public:
  using policy_framework::TopicTerm<MsgT>::TopicTerm;

  /// Take the latest message, when it is a new and valid one.
  /// @return Whether a valid message was received.
  bool ready(const policy_framework::DataStore &) override
  {
    const auto in = this->latest();
    if (!in.msg || in.msg == seen_)
    {
      return valid_;
    }
    seen_ = in.msg;
    Values values{};
    const bool malformed =
      !convert(*in.msg, values) ||
      !std::all_of(values.begin(), values.end(), [](float v) { return std::isfinite(v); });
    if (malformed != malformed_)
    {
      // Edge triggered: this runs in the control cycle.
      RCLCPP_WARN_EXPRESSION(logger_, malformed, "Ignoring malformed messages");
      RCLCPP_INFO_EXPRESSION(logger_, !malformed, "Messages are valid again");
      malformed_ = malformed;
    }
    if (malformed)
    {
      return valid_;
    }
    values_ = values;
    stamp_ = this->stamp_of(*in.msg, in.receive_time);
    valid_ = true;
    return true;
  }

  /// Write the message taken by ready().
  /// @return Its header stamp, its receive time when that is not set.
  double compute(
    const policy_framework::DataStore &, const policy_framework::TensorMap &, float * out) override
  {
    std::copy(values_.begin(), values_.end(), out);
    return stamp_;
  }

protected:
  using Values = std::array<float, N>;

  /**
   * @brief Convert @p msg to the values of the term. Called from the control cycle, once per
   *        message; the caller checks that the values are finite.
   * @return false to ignore a malformed message.
   */
  virtual bool convert(const MsgT & msg, Values & values) const = 0;

  size_t configure_term(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo &) override
  {
    logger_ = ctx.node->get_logger().get_child(ctx.name);
    return N;
  }

private:
  rclcpp::Logger logger_ = rclcpp::get_logger("stamped_term");
  std::shared_ptr<const MsgT> seen_;  ///< The last message looked at, valid or not.
  Values values_{};                   ///< Of the last valid message, as stamp_.
  double stamp_ = 0.0;
  bool valid_ = false;      ///< A valid message was received.
  bool malformed_ = false;  ///< The last message was not valid.
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__STAMPED_TERM_HPP_
