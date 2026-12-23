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

#ifndef POLICY_FRAMEWORK__CORE__POLICY_PIPELINE_HPP_
#define POLICY_FRAMEWORK__CORE__POLICY_PIPELINE_HPP_

#include <atomic>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "policy_framework/core/data_store.hpp"
#include "policy_framework/plugin_interfaces.hpp"

namespace policy_framework
{

/// One policy: its three stages plus switching behaviour.
struct Policy
{
  std::string name;
  std::shared_ptr<Preprocessor> preprocessor;
  std::shared_ptr<Inference> inference;
  std::shared_ptr<Postprocessor> postprocessor;
  /// > 0: after this many steps the pipeline switches back to the policy that was running before
  /// this one (the restarted one after a restart).
  int max_steps = 0;
  /// false: switch requests are rejected while this policy is active (e.g. a jump motion).
  bool interruptible = true;
};

/**
 * @brief Holds the configured policies and runs the active one, one step per control cycle.
 *
 * Switching is requested from any thread with request_switch() and applied at the beginning
 * of the next step(), so a cycle never mixes two policies. On activation the policy's
 * preprocessor and postprocessor are activate()d. A policy keeps its memory (previous outputs,
 * preprocessor history) across a switch away and back, like pal_policy_deployer; it is only
 * cleared (outputs zeroed, Preprocessor::clear()) before its first activation and after
 * restart(). While a policy is not active its preprocessor observe()s every step instead, so
 * that this memory follows the robot.
 *
 * Policies must all be added before the first step(); step() itself does not allocate unless
 * the plugins do.
 */
class PolicyPipeline
{
public:
  enum class Status
  {
    OK,                ///< Commands were written.
    WAITING_FOR_DATA,  ///< The preprocessor is still missing inputs; no command written.
    ERROR              ///< A stage failed, the model answered a non-finite value, or there is
                       ///< no policy; no command written.
  };

  /**
   * @brief Add a configured policy. The first one added is the default, active at start.
   * @throws std::invalid_argument on duplicate name, missing stage, max_steps or
   *         interruptible: false on the first (default) policy, or an input stamp of the
   *         preprocessor with a max_age whose max_age_on_fault is not a stop (is_stop()).
   */
  void add_policy(Policy policy);

  /**
   * @brief Ask to activate @p name at the next step(). Thread-safe.
   * @param name Policy to activate. Requesting the active policy succeeds and changes nothing
   *        (it is not activated again, so its state such as the history is kept).
   * @param[out] message Human readable outcome.
   * @return false when @p name is unknown, the active policy is not interruptible, switches
   *         are held (hold()), or a switch is already pending (an earlier request, or the
   *         return of a max_steps policy): the first one wins, so an accepted request is never
   *         overwritten before it applies.
   */
  bool request_switch(const std::string & name, std::string & message);

  /**
   * @brief Clear every policy and activate the one at @p start (default: the first one) at the
   *        next step(). Thread-safe.
   *
   * Bypasses the interruptible check; meant for the host's (re)activation and for a safety reset
   * after a latched stop (PolicyRunner::apply_safety_reset()), not for users.
   * @param start Index of the policy to start: 0 (the default one) or one startable() returned.
   */
  void restart(size_t start)
  {
    // Not a pending request: one accepted right after it (the hold lifts last) applies at the
    // first step, after the restarted policy took over.
    requested_.store(-1);
    restart_to_.store(static_cast<int>(start));
    held_.store(nullptr);
  }

  /**
   * @return Index of policy @p name if a restart() may start it, i.e. it could be the default
   *         one (no max_steps, interruptible); else nothing, with the reason in @p why.
   */
  std::optional<size_t> startable(const std::string & name, std::string & why) const;

  /**
   * @brief Refuse switch requests until restart(), with @p reason in their message (e.g. the
   *        host is inactive, a safety stop is latched): the restart() that ends it would drop
   *        an accepted switch. Thread-safe and real-time safe.
   * @param reason Static string (e.g. a literal): only its address is kept.
   */
  void hold(const char * reason) { held_.store(reason); }

  /// Postprocessor::initial_commands() of the policy at @p start (see restart()). Not for the
  /// control cycle.
  void write_initial_commands(DataStore & commands, size_t start)
  {
    if (!entries_.empty())
    {
      entries_.at(start).policy.postprocessor->initial_commands(commands);
    }
  }

  /**
   * @brief Run one step of the active policy (applying any pending switch first).
   * @param state Inputs, read by the preprocessor.
   * @param commands Outputs, written by the postprocessor.
   * @return OK, WAITING_FOR_DATA, or ERROR with its reason in error().
   */
  Status step(const DataStore & state, DataStore & commands);

  /**
   * @return Stamp of the observation of the last successful step: the oldest known input
   *         stamp of the active preprocessor, excluding inputs fed back from previous outputs
   *         and user commands (0 when unknown). The commands of that step carry this stamp. Read it
   * from the thread calling step().
   */
  double observation_stamp() const { return observation_stamp_; }
  /// Durations of the stages of the last step, in microseconds. A stage that did not run in
  /// that step (e.g. inference and postprocessor while waiting for data) measures 0.
  struct StageTimes
  {
    double preprocessor_us = 0.0;
    double inference_us = 0.0;
    double postprocessor_us = 0.0;
  };
  /// @return Stage durations of the last step. Read from the thread calling step().
  const StageTimes & stage_times() const { return stage_times_; }

  /// @return Why the last step returned Status::ERROR (empty before any error). Read from the
  ///         thread calling step().
  const std::string & error() const { return error_; }

  /// @return Input stamps of the active policy's last step. Read from the thread calling step().
  const InputStamps & input_stamps() const
  {
    return entries_.at(active_.load()).policy.preprocessor->input_stamps();
  }

  /// @return The inputs the active policy's preprocessor is still waiting for (see
  ///         Preprocessor::missing_inputs()). Allocates: call it to explain a WAITING_FOR_DATA
  ///         step, not on every step. Read from the thread calling step().
  std::vector<std::string> missing_inputs(const DataStore & state) const
  {
    return entries_.at(active_.load()).policy.preprocessor->missing_inputs(state);
  }

  /// @return Index of the active policy, in the order they were added. Thread-safe.
  size_t active_index() const { return active_.load(); }
  /// @return Name of the active policy. Thread-safe.
  const std::string & active_policy() const { return entries_.at(active_.load()).policy.name; }
  /**
   * @return Index of the policy to resume after a restart: the active one, or the one it
   *         returns to when it is a max_steps policy (resuming a motion half-way would replay
   *         its end); the restarted one while a restart() is pending. Call it while step() does
   *         not run (e.g. the host is inactive).
   */
  size_t resumable_index() const
  {
    if (const int restart_to = restart_to_.load(); restart_to >= 0)
    {
      return static_cast<size_t>(restart_to);
    }
    const size_t active = active_.load();
    return entries_.at(active).policy.max_steps > 0 ? return_to_ : active;
  }
  /// @return All policies, in the order they were added.
  std::vector<std::string> policy_names() const;

private:
  struct Entry
  {
    Policy policy;
    TensorMap inputs;
    TensorMap outputs;
    bool needs_clear = true;  ///< Only touched from step().
  };

  std::vector<Entry> entries_;
  std::atomic<size_t> active_{0};
  /// Pending switch request (-1: none), written by any thread, consumed by step().
  std::atomic<int> requested_{-1};
  /// Policy a pending restart() starts (-1: none), consumed by step().
  std::atomic<int> restart_to_{-1};
  /// Why switch requests are refused (see hold()), nullptr while they are accepted.
  std::atomic<const char *> held_{nullptr};
  // Only touched from step().
  bool needs_activate_ = true;
  int steps_ = 0;
  /// Where a policy with max_steps returns to, unless a switch is already pending then.
  size_t return_to_ = 0;
  double observation_stamp_ = 0.0;
  StageTimes stage_times_;
  std::string error_;
};

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__CORE__POLICY_PIPELINE_HPP_
