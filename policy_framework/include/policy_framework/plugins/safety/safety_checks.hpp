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

#include <algorithm>
#include <cstdint>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include "policy_framework/core/latest_message.hpp"
#include "policy_framework_msgs/msg/mock_fault.hpp"
#include "policy_framework/plugin_interfaces.hpp"

namespace policy_framework
{

/**
 * @brief The `prefix_patterns` of a check with `<prefix>/<interface>` entries: one pattern per
 *        prefix pattern and interface, with the entry its matches get (see
 *        SafetyCheck::state_patterns()).
 */
template<typename Entry>
class PrefixPatterns
{
public:
  /// Forget the patterns, for a new configure().
  void clear() {patterns_.clear(); configured_ = 0;}

  /// @throws std::runtime_error when @p prefix_pattern is not a valid regular expression.
  void add(
    const std::string & check, const std::string & prefix_pattern,
    const std::string & interface, const Entry & entry)
  {
    // Grouped, so that an alternation in the prefix does not swallow the interface.
    const auto text = "(?:" + prefix_pattern + ")/" + regex_escape(interface);
    try {
      patterns_.push_back({text, std::regex(text), entry});
    } catch (const std::regex_error & e) {
      throw std::runtime_error(
              check + ": invalid prefix pattern '" + prefix_pattern + "': " + e.what());
    }
  }

  /// Remember that the first @p n entries come from configure(), to keep them in bind().
  void set_configured(size_t n) {configured_ = n;}

  std::vector<std::string> texts() const
  {
    std::vector<std::string> out;
    for (const auto & p : patterns_) {out.push_back(p.text);}
    return out;
  }

  /// Replace the entries of a previous bind() by one per state interface of @p names that a
  /// pattern matches, unless configure() already registered it.
  void bind(const std::vector<std::string> & names, DataStore & state, std::vector<Entry> & entries)
  const
  {
    entries.erase(entries.begin() + static_cast<std::ptrdiff_t>(configured_), entries.end());
    for (const auto & name : names) {
      for (const auto & p : patterns_) {
        if (!std::regex_match(name, p.regex)) {continue;}
        const auto index = state.add(name);
        if (std::none_of(
            entries.begin(), entries.end(), [&](const Entry & e) {return e.index == index;}))
        {
          entries.push_back(p.entry);
          entries.back().index = index;
        }
        break;  // one entry per name, from the first pattern matching it
      }
    }
  }

private:
  struct Pattern
  {
    std::string text;
    std::regex regex;
    Entry entry;  ///< What a match is checked with; its index is set by bind().
  };
  std::vector<Pattern> patterns_;
  size_t configured_ = 0;
};

/**
 * @brief SafetyCheck that keeps state entries `<prefix>/<interface>` within bounds, e.g. motor
 *        temperatures below a limit or actuator error codes at 0.
 *
 * Parameters (under `<name>.`):
 * - `prefixes` (string array): e.g. joint or actuator names
 * - `prefix_patterns` (string array): regular expressions of further prefixes, matching a whole
 *   prefix, e.g. `.*_actuator` for every actuator; their entries are the state interfaces the
 *   host claims for them (only the controller can: see SafetyCheck::state_patterns()). At
 *   least one of `prefixes` and `prefix_patterns` is needed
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
  /// @throws std::runtime_error when an interface has neither `min` nor `max`, when its
  ///         hysteresis leaves no value to pass again, without `prefixes` nor
  ///         `prefix_patterns`, or on an invalid prefix pattern.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  /// @return escalation.on_fault when escalation.count is set; nothing otherwise.
  std::vector<FaultReaction> possible_reactions() const override;
  void reset() override;

  /// @return One pattern per `prefix_patterns` entry and interface: `(?:<prefix>)/<interface>`.
  std::vector<std::string> state_patterns() const override {return patterns_.texts();}
  void bind_state(const std::vector<std::string> & names, DataStore & state) override
  {
    patterns_.bind(names, state, entries_);
  }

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
  PrefixPatterns<Entry> patterns_;
  int trigger_cycles_ = 1;
  int escalation_count_ = 0;  ///< 0: no escalation.
  FaultReaction escalation_reaction_ = FaultReaction::ERROR;
};

/**
 * @brief SafetyCheck that fails when a state entry `<prefix>/<interface>` changes more than
 *        `<interface>.max_delta` between two cycles, e.g. an encoder glitch.
 *
 * Parameters (under `<name>.`):
 * - `prefixes`, `prefix_patterns`, `interfaces` (string arrays): the entries, as for
 *   StateBoundsCheck
 * - `<interface>.max_delta` (double, required, > 0): largest change between two cycles
 *
 * The first value received after configure() or reset() is never a jump. A non-finite value is
 * a jump. A wrapping value (the position of a continuous joint reported in [-pi, pi]) jumps by
 * 2 pi at the wrap: do not check those.
 */
class JumpCheck : public SafetyCheck
{
public:
  /// @throws std::runtime_error when an interface has no `max_delta` above zero, without
  ///         `prefixes` nor `prefix_patterns`, or on an invalid prefix pattern.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  void reset() override;

  /// @return One pattern per `prefix_patterns` entry and interface: `(?:<prefix>)/<interface>`.
  std::vector<std::string> state_patterns() const override {return patterns_.texts();}
  void bind_state(const std::vector<std::string> & names, DataStore & state) override
  {
    patterns_.bind(names, state, entries_);
  }

private:
  struct Entry
  {
    size_t index;
    double max_delta;
    double previous = 0.0;
    bool has_previous = false;
  };
  std::vector<Entry> entries_;
  PrefixPatterns<Entry> patterns_;
};

/**
 * @brief SafetyCheck that fails when the two position measurements of a joint disagree: the
 *        state entries `<joint>/absolute_position` and `<joint>/position` differ more than
 *        `tolerance`, e.g. a slipping incremental encoder or a wrong homing.
 *
 * Parameters (under `<name>.`):
 * - `joints` (string array): the compared joints
 * - `tolerance` (double, required, > 0): largest allowed difference
 * - `persist` (bool, default false): once failed, keep failing until reset() (see
 *   SafetyCheck::reset()), even when the positions agree again. Only changes something for
 *   `on_fault: neutral_commands`, the one reaction that recovers by itself.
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
 * - `prefixes`, `prefix_patterns`, `interfaces` (string arrays): the entries, as for
 *   StateBoundsCheck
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
  /// @throws std::runtime_error when an interface has no `fault_values`, without `prefixes`
  ///         nor `prefix_patterns`, or on an invalid prefix pattern.
  void configure(const PluginContext & ctx, const DataStore & commands, DataStore & state) override;
  Verdict check(const DataStore & state, double now, std::string & reason) override;
  /// Forgets a persisting failure.
  void reset() override;

  /// @return One pattern per `prefix_patterns` entry and interface: `(?:<prefix>)/<interface>`.
  std::vector<std::string> state_patterns() const override {return patterns_.texts();}
  void bind_state(const std::vector<std::string> & names, DataStore & state) override
  {
    patterns_.bind(names, state, entries_);
  }

private:
  struct Entry
  {
    size_t index;
    std::vector<int64_t> fault_values;
  };
  static bool in_fault(const Entry & e, double v);

  std::vector<Entry> entries_;
  PrefixPatterns<Entry> patterns_;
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
