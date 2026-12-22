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

#ifndef POLICY_FRAMEWORK_MJLAB__STAMPED_COMMAND_TERM_HPP_
#define POLICY_FRAMEWORK_MJLAB__STAMPED_COMMAND_TERM_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "fmt/format.h"
#include "policy_framework/interfaces/observation_term.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief User command term of @p N values read from a stamped message, e.g. a goal position.
 *        A derived term only implements values().
 *
 * Parameters (under `<policy>.terms.<term>.`), besides `topic`:
 * - `timeout` (double, default 1.0 s, above zero): see policy_framework::CommandTerm. A goal sent
 *   once is dropped after it.
 * - `neutral` (double array of @p N finite values, required): the neutral command, in the order
 *   the term writes. Required because no value is neutral for every goal: zeros keep a robot in
 *   place when the goal is relative to its base, but send it to the origin of a fixed frame.
 *
 * Always ready. The neutral command replaces the message before the first one, after `timeout`,
 * while the CommandGate is closed and when a value is not finite (see CommandTerm).
 *
 * The values are written as received: `header.frame_id` is neither checked nor transformed, so
 * the publisher must use the frame the policy was trained with.
 *
 * @throws std::runtime_error in configure() on an invalid `neutral` or `timeout`.
 */
template <typename MsgT, size_t N>
class StampedCommandTerm : public policy_framework::CommandTerm<MsgT>
{
public:
  /// @param default_topic Topic when the `topic` parameter is not set.
  explicit StampedCommandTerm(const std::string & default_topic)
  : policy_framework::CommandTerm<MsgT>(default_topic, 1.0)
  {
  }

protected:
  using Values = std::array<double, N>;

  /// @return The values of @p msg, in the order of the term. Called from the control cycle.
  virtual Values values(const MsgT & msg) const = 0;

  size_t configure_command(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo &) override
  {
    const auto neutral =
      policy_framework::get_parameter<std::vector<double>>(ctx, "neutral", std::vector<double>{});
    Values v{};
    if (neutral.size() == N)
    {
      std::copy(neutral.begin(), neutral.end(), v.begin());
      write(v, neutral_.data());
    }
    if (
      neutral.size() != N ||
      !std::all_of(neutral_.begin(), neutral_.end(), [](float f) { return std::isfinite(f); }))
    {
      throw std::runtime_error(fmt::format("{}.neutral must be {} finite values", ctx.name, N));
    }
    return N;
  }

  void write_command(const MsgT & msg, const policy_framework::DataStore &, float * out) override
  {
    write(values(msg), out);
  }

  void write_neutral(const policy_framework::DataStore &, float * out) override
  {
    std::copy(neutral_.begin(), neutral_.end(), out);
  }

private:
  /// Write @p v as the model gets it; a value that is not finite is refused by the callers.
  static void write(const Values & v, float * out)
  {
    std::transform(v.begin(), v.end(), out, [](double x) { return static_cast<float>(x); });
  }

  std::array<float, N> neutral_{};
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__STAMPED_COMMAND_TERM_HPP_
