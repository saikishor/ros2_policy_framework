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

#ifndef POLICY_FRAMEWORK__PLUGINS__SAFETY__SAFETY_CHECKS_HPP_
#define POLICY_FRAMEWORK__PLUGINS__SAFETY__SAFETY_CHECKS_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "policy_framework/core/latest_message.hpp"
#include "policy_framework_msgs/msg/mock_fault.hpp"
#include "policy_framework/plugin_interfaces.hpp"

namespace policy_framework
{

/**
 * @brief SafetyCheck that keeps state entries `<prefix>/<interface>` within bounds, e.g. motor
 *        temperatures below a limit or actuator error codes at 0.
 *
 * Parameters (under `<name>.`):
 * - `prefixes` (string array): e.g. joint or actuator names
 * - `interfaces` (string array): e.g. `temperature`, `error_code`; one entry per prefix each
 * - `<interface>.min`, `<interface>.max` (double, default unbounded): at least one of them
 * - `<interface>.hysteresis` (double, default 0): once an entry failed, it passes again only
 *   within [min + hysteresis, max - hysteresis], so that a value hovering at a bound does not
 *   toggle the check (e.g. fail at 80 degrees, pass again below 70)
 * - `trigger_cycles` (int, default 1): consecutive violations of an entry before it fails, to
 *   ride out a single noisy reading
 * - `escalation.count` (int, default 0: never), `escalation.on_fault` (default `error`): from
 *   this many entries failing at once, the check asks for that reaction instead of its
 *   configured `on_fault` (e.g. one actuator in error: neutral commands, two or more: error)
 *
 * A non-finite value is a violation; an entry never received is not checked.
 */
class StateBoundsCheck : public SafetyCheck
{
public:
  /// @throws std::runtime_error when an interface has neither `min` nor `max`, or when its
  ///         hysteresis leaves no value to pass again.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  /// @return escalation.on_fault when escalation.count is set; nothing otherwise.
  std::vector<FaultReaction> possible_reactions() const override;
  void reset() override;

private:
  struct Entry
  {
    size_t index;
    double min;
    double max;
    double hysteresis;
    int violations = 0;  ///< In a row.
    bool failed = false;  ///< Until the value is back within the bounds minus the hysteresis.
  };
  std::vector<Entry> entries_;
  int trigger_cycles_ = 1;
  int escalation_count_ = 0;  ///< 0: no escalation.
  FaultReaction escalation_reaction_ = FaultReaction::ERROR;
};

/**
 * @brief SafetyCheck that fails when a state entry `<prefix>/<interface>` changes more than
 *        `<interface>.max_delta` between two cycles, e.g. an encoder glitch.
 *
 * Parameters (under `<name>.`):
 * - `prefixes`, `interfaces` (string arrays): the entries, as for StateBoundsCheck
 * - `<interface>.max_delta` (double, required, > 0): largest change between two cycles
 *
 * The first value received after configure() or reset() is never a jump. A non-finite value is
 * a jump. A wrapping value (the position of a continuous joint reported in [-pi, pi]) jumps by
 * 2 pi at the wrap: do not check those.
 */
class JumpCheck : public SafetyCheck
{
public:
  /// @throws std::runtime_error when an interface has no `max_delta` above zero.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  void reset() override;

private:
  struct Entry
  {
    size_t index;
    double max_delta;
    double previous = 0.0;
    bool has_previous = false;
  };
  std::vector<Entry> entries_;
};

/**
 * @brief SafetyCheck that fails when the two position measurements of a joint disagree: the
 *        state entries `<joint>/absolute_position` and `<joint>/<position_interface>` differ
 *        more than `tolerance`, e.g. a slipping incremental encoder or a wrong homing.
 *
 * Parameters (under `<name>.`):
 * - `joints` (string array): the compared joints
 * - `position_interface` (string, default `position`): the entry compared with the absolute
 *   one; e.g. `incremental_position` when the controller's `state_interface_remap` reads
 *   `<joint>/position` from the absolute encoder and `<joint>/incremental_position` from the
 *   position interface, so that the check still sees the incremental encoder
 * - `tolerance` (double, required, > 0): largest allowed difference
 * - `persist` (bool, default false): once failed, keep failing until reset() (see
 *   SafetyCheck::reset()), even when the positions agree again. Only changes something for
 *   `on_fault: neutral_commands`, the one reaction that recovers by itself; the stops stay on
 *   until reset anyway, and hosts refuse it with `on_fault: log`.
 *
 * A non-finite position fails; a joint is not checked until both entries were received. Values
 * that wrap differently (a continuous joint reported in [0, 2 pi] by one and [-pi, pi] by the
 * other) are not handled.
 */
class EncoderMismatchCheck : public SafetyCheck
{
public:
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  /// @throws std::runtime_error when both entries of a joint read the same source, e.g.
  ///         `<joint>/position` remapped to the absolute encoder: it would never fail.
  void validate(const DataStore & state) const override;
  /// Forgets a persisting failure.
  void reset() override;

private:
  struct Joint
  {
    size_t absolute;
    size_t position;
  };
  std::vector<Joint> joints_;
  double tolerance_ = 0.0;
  bool persist_ = false;
  /// With persist: the reason of the first failure since reset(); empty while none.
  std::string persisted_reason_;
};

/**
 * @brief SafetyCheck that fails while a state entry `<prefix>/<interface>` has one of the values
 *        that mean a fault, e.g. an actuator mode in error or a false hardware `is_safe` flag
 *        (what rl_safety_controller watched).
 *
 * Parameters (under `<name>.`):
 * - `prefixes`, `interfaces` (string arrays): the entries, as for StateBoundsCheck
 * - `<interface>.fault_values` (int array, required): the values that fail, compared after
 *   rounding to the nearest integer, e.g. `mode.fault_values: [103]`, `is_safe.fault_values: [0]`
 * - `persist` (bool, default false): once failed, keep failing until reset(), as for
 *   EncoderMismatchCheck
 *
 * Unlike StateBoundsCheck, the faulty values need not be at either end of the range (a mode
 * code). The reason names every failing entry. A non-finite value fails; an entry never received
 * is not checked.
 */
class StateValueCheck : public SafetyCheck
{
public:
  /// @throws std::runtime_error when an interface has no `fault_values`.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  /// Forgets a persisting failure.
  void reset() override;

private:
  struct Entry
  {
    size_t index;
    std::vector<int64_t> fault_values;
  };
  static bool in_fault(const Entry & e, double v);

  std::vector<Entry> entries_;
  bool persist_ = false;
  /// With persist: the reason of the first failure since reset(); empty while none.
  std::string persisted_reason_;
};

/**
 * @brief Fails on request, to see how the robot really reacts to a fault in a given situation.
 *
 * Subscribes to `topic` (default `~/<name>`, policy_framework_msgs/msg/MockFault) and fails on
 * every cycle while the latest message has `fault: true`, with the message's `reaction` (empty: the
 * check's on_fault), for its `duration` (seconds, 0: until the next message; the time is the
 * `now` the host passes, on the receive time clock). A message may ask only for the reactions listed in `reactions` (declared
 * through possible_reactions(), so that the host checks its executors at configure); an unknown
 * name asks for error, and the host applies error for a valid but undeclared one. Like any
 * fault, all but neutral_commands stay latched until the host clears them, which also calls
 * reset() (see SafetyCheck::reset()): it forgets the latest message, so that it does not
 * fault again at once.
 *
 * E.g. `ros2 topic pub --once /policy_controller/mock policy_framework_msgs/msg/MockFault
 * "{fault: true, reaction: damp}"`.
 */
class MockSafetyCheck : public SafetyCheck
{
public:
  /// @throws std::exception on an unknown name in `reactions`.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  std::vector<FaultReaction> possible_reactions() const override {return reactions_;}
  void reset() override;

private:
  LatestMessage<policy_framework_msgs::msg::MockFault> topic_;
  /// The message that was the latest at reset(): ignored. Compared by address only.
  std::shared_ptr<const policy_framework_msgs::msg::MockFault> forgotten_;
  std::vector<FaultReaction> reactions_;
};

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__PLUGINS__SAFETY__SAFETY_CHECKS_HPP_
