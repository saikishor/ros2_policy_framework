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

#ifndef POLICY_FRAMEWORK_TERMS__STAMPED_COMMAND_TERM_HPP_
#define POLICY_FRAMEWORK_TERMS__STAMPED_COMMAND_TERM_HPP_

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "fmt/format.h"
#include "fmt/ranges.h"
#include "policy_framework/core/kinematics.hpp"
#include "policy_framework/interfaces/observation_term.hpp"
#include "rclcpp/logging.hpp"

namespace policy_framework_terms
{

/**
 * @brief User command term of up to @p N values read from a stamped message, e.g. a goal position.
 *        A derived term only implements values().
 *
 * Parameters (under `<policy>.terms.<term>.`), besides `topic`:
 * - `timeout` (double, default 1.0 s, above zero): see policy_framework::CommandTerm. A goal sent
 *   once is dropped after it.
 * - `target_frame` (string, required): the frame the policy expects the command in.
 * - `components` (string array, default component_names()): the values the term writes, in this
 *   order, each at most once. Those of a quaternion are written together or not at all: a part of
 *   it is no rotation.
 * - `neutral` (double array of finite values): the neutral command, one value for each of
 *   `components`, in that order, and in `target_frame`.
 * - `controlled_frame` (string): the link the command moves, e.g. a hand. The neutral command is
 *   then where it is in `target_frame` when it is first needed: at the start of the policy and each
 *   time the command is lost. It is held from then on, since following the link would let it drift.
 *   Needs the kinematic model with both links, and the term is not ready before the first joint
 *   state.
 *
 * One of `neutral` and `controlled_frame` is required, not both. No value is neutral for every
 * goal: zeros keep a robot in place when the goal is relative to its base, but send it to the
 * origin of a fixed frame.
 *
 * A message whose `header.frame_id` is `target_frame` is written as received, whether or not that
 * is a link of the robot. One in another link is transformed with the kinematic model
 * (`kinematics.enabled`), when `target_frame` is a link too. This is done on every cycle with the
 * current joint state: a goal stays fixed to the frame of its message, not to where that frame was
 * at the header stamp. Any other frame, an empty one included, gives the neutral command, and so
 * does a transform before the first joint state.
 *
 * Always ready without `controlled_frame`. The neutral command replaces the message before the
 * first one, after `timeout`, while the CommandGate is closed and when a written value is not
 * finite (see CommandTerm). The whole message is transformed before `components` are picked, so
 * there a value that is not written counts too.
 *
 * @p N is 3 (a position), 4 (a quaternion) or 7 (a position then a quaternion). Quaternions are
 * w, x, y, z by default (the order of mjlab), written normalized, and one with a zero or non-finite
 * norm counts as not finite. Their sign is kept, a transform turning them by the shortest rotation
 * between the frames (at most half a turn). The one of `controlled_frame` has the
 * sign closest to the last command, w >= 0 without any.
 *
 * @throws std::runtime_error in configure() on an invalid `neutral`, `components`, `timeout` or
 *         `controlled_frame`, or an empty `target_frame`.
 */
template <typename MsgT, size_t N>
class StampedCommandTerm : public policy_framework::CommandTerm<MsgT>
{
  static_assert(N == 3 || N == 4 || N == 7, "a position, a quaternion or both");

public:
  /// @param default_topic Topic when the `topic` parameter is not set.
  explicit StampedCommandTerm(const std::string & default_topic)
  : policy_framework::CommandTerm<MsgT>(default_topic, 1.0)
  {
  }

  bool ready(const policy_framework::DataStore &) override
  {
    return !controlled_ || kinematics_->ready();
  }

  void activate() override
  {
    held_ = false;
    last_ = {};
  }

protected:
  using Values = std::array<double, N>;

  /// @return The names of the values, in the default order.
  static std::vector<std::string> component_names()
  {
    if constexpr (N == 3)
    {
      return {"x", "y", "z"};
    }
    else if constexpr (N == 4)
    {
      return {"w", "x", "y", "z"};
    }
    else
    {
      return {"x", "y", "z", "qw", "qx", "qy", "qz"};
    }
  }

  /// @return The values of @p msg, in the order of component_names(). Called from the control
  ///         cycle.
  virtual Values values(const MsgT & msg) const = 0;

  size_t configure_command(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo &) override
  {
    const auto names = component_names();
    const auto components =
      policy_framework::get_parameter<std::vector<std::string>>(ctx, "components", names);
    order_.clear();
    for (const auto & component : components)
    {
      const auto i =
        static_cast<size_t>(std::find(names.begin(), names.end(), component) - names.begin());
      if (i == N || std::find(order_.begin(), order_.end(), i) != order_.end())
      {
        order_.clear();  // refused below
        break;
      }
      order_.push_back(i);
    }
    if (order_.empty())
    {
      throw std::runtime_error(
        fmt::format(
          "{}.components must be some of [{}], each at most once", ctx.name,
          fmt::join(names, ", ")));
    }
    if constexpr (N > 3)
    {
      const auto written =
        std::count_if(order_.begin(), order_.end(), [](size_t i) { return i >= N - 4; });
      if (written != 0 && written != 4)
      {
        throw std::runtime_error(
          ctx.name + ".components must have the four values of the quaternion or none");
      }
    }
    const auto controlled =
      policy_framework::get_parameter<std::string>(ctx, "controlled_frame", "");
    const auto neutral =
      policy_framework::get_parameter<std::vector<double>>(ctx, "neutral", std::vector<double>{});
    Values v{};
    neutral_.assign(order_.size(), 0.0F);
    if (neutral.size() == order_.size())
    {
      for (size_t i = 0; i < order_.size(); ++i)
      {
        v[order_[i]] = neutral[i];
      }
      write(v, neutral_.data());
    }
    if (controlled.empty() == neutral.empty())
    {
      throw std::runtime_error(ctx.name + " needs either neutral or controlled_frame");
    }
    if (controlled.empty() && (neutral.size() != order_.size() || !finite(neutral_.data())))
    {
      throw std::runtime_error(
        fmt::format(
          "{}.neutral must be {} finite values{}", ctx.name, order_.size(),
          order_.size() > 3 ? ", with a nonzero quaternion" : ""));
    }
    target_name_ = policy_framework::get_parameter<std::string>(ctx, "target_frame", "");
    if (target_name_.empty())
    {
      throw std::runtime_error(ctx.name + ".target_frame is required");
    }
    logger_ = ctx.node->get_logger().get_child(ctx.name);
    kinematics_ = ctx.kinematics;
    target_ = kinematics_ ? kinematics_->find_frame(target_name_) : std::nullopt;
    if (!target_)
    {
      RCLCPP_INFO(
        logger_, "Only commands in '%s' are used: %s", target_name_.c_str(),
        kinematics_ ? "it is not a link of the robot" : "kinematics.enabled is false");
    }
    controlled_ =
      target_ && !controlled.empty() ? kinematics_->find_frame(controlled) : std::nullopt;
    if (!controlled.empty() && (!controlled_ || controlled_ == target_))
    {
      throw std::runtime_error(
        fmt::format(
          "{}.controlled_frame '{}' needs kinematics.enabled, and to be a link of the robot other "
          "than target_frame '{}', also a link",
          ctx.name, controlled, target_name_));
    }
    held_ = false;
    return order_.size();
  }

  /// @return Whether @p msg is in the target frame or can be transformed to it.
  bool usable(const MsgT & msg) override
  {
    const std::string & frame = msg.header.frame_id;
    if (frame == target_name_)
    {
      return true;
    }
    if (source_name_ != frame)
    {
      // Looked up, and logged, only when the frame changes: this runs in the control cycle.
      source_name_ = frame;
      source_ = target_ ? kinematics_->find_frame(frame) : std::nullopt;
      if (!source_)
      {
        RCLCPP_WARN(
          logger_, "Cannot transform commands from '%s' to '%s', using the neutral command",
          frame.c_str(), target_name_.c_str());
      }
    }
    return source_ && kinematics_->ready();
  }

  void write_command(const MsgT & msg, const policy_framework::DataStore &, float * out) override
  {
    Values v = values(msg);
    if (msg.header.frame_id != target_name_)
    {
      transform(kinematics_->transform(*source_, *target_), v);  // usable() found both
    }
    write(v, out);
    if (finite(out))
    {
      held_ = false;
      last_ = v;
    }
  }

  void write_neutral(const policy_framework::DataStore &, float * out) override
  {
    if (controlled_ && !held_)
    {
      Values v{};  // the origin of the controlled frame, not turned
      if constexpr (N > 3)
      {
        v[N - 4] = 1.0;
      }
      transform(kinematics_->transform(*controlled_, *target_), v);
      if constexpr (N > 3)
      {
        if (std::inner_product(v.end() - 4, v.end(), last_.end() - 4, 0.0) < 0.0)
        {
          // q and -q are the same rotation, but the policy would see a jump from the last command.
          std::transform(v.end() - 4, v.end(), v.end() - 4, std::negate<>());
        }
      }
      write(v, neutral_.data());
      held_ = true;
    }
    std::copy(neutral_.begin(), neutral_.end(), out);
  }

private:
  /// @return Whether the values written at @p out are all finite.
  bool finite(const float * out) const
  {
    return std::all_of(out, out + order_.size(), [](float f) { return std::isfinite(f); });
  }

  /// Move @p v from the frame at @p pose in the target frame to the target frame.
  static void transform(const Eigen::Isometry3d & pose, Values & v)
  {
    if constexpr (N != 4)
    {
      Eigen::Map<Eigen::Vector3d> p(v.data());
      p = (pose * p).eval();
    }
    if constexpr (N > 3)
    {
      Eigen::Quaterniond r(pose.linear());
      if (r.w() < 0.0)
      {
        // The conversion returns either sign: the policy would see a jump as the joints move.
        r.coeffs() = -r.coeffs();
      }
      double * q = v.data() + N - 4;
      r = r * Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
      q[0] = r.w();
      q[1] = r.x();
      q[2] = r.y();
      q[3] = r.z();
    }
  }

  /// Write the `components` of @p v as the model gets them, in their order; a value that is not
  /// finite is refused by the callers.
  void write(Values v, float * out) const
  {
    if constexpr (N > 3)
    {
      double * q = v.data() + N - 4;
      double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
      if (!std::isfinite(norm) || norm < 1e-6)
      {
        // Dividing by an overflowed norm would write zeros, which pass for a value.
        norm = std::numeric_limits<double>::quiet_NaN();
      }
      std::transform(q, q + 4, q, [norm](double x) { return x / norm; });
    }
    std::transform(
      order_.begin(), order_.end(), out, [&v](size_t i) { return static_cast<float>(v[i]); });
  }

  std::vector<size_t> order_;  ///< Index in component_names() of each value written.
  std::vector<float> neutral_;
  rclcpp::Logger logger_ = rclcpp::get_logger("stamped_command_term");
  std::shared_ptr<policy_framework::Kinematics> kinematics_;
  std::string target_name_;
  std::optional<size_t> target_;      ///< Empty: not a link, nothing can be transformed.
  std::optional<size_t> controlled_;  ///< Of controlled_frame; empty: neutral is given.
  bool held_ = false;                 ///< neutral_ is where controlled_ was, not to be updated.
  Values last_{};                     ///< Last command written since the activation; zeros: none.
  std::optional<std::string> source_name_;  ///< Last frame of a message other than the target.
  std::optional<size_t> source_;            ///< Of source_name_; empty: it cannot be transformed.
};

}  // namespace policy_framework_terms

#endif  // POLICY_FRAMEWORK_TERMS__STAMPED_COMMAND_TERM_HPP_
