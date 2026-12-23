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

#include "policy_framework/core/policy_pipeline.hpp"

#include <fmt/ranges.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace policy_framework
{

namespace
{
/// @return Why @p policy cannot be the one a restart starts, as the default one (nullptr: it can).
const char * why_not_startable(const Policy & policy)
{
  if (policy.max_steps > 0)
  {
    // Its return would be to itself: a reactivation every max_steps steps.
    return "it has nothing to return to after max_steps, set it to 0";
  }
  if (!policy.interruptible)
  {
    // No switch could ever leave it: the other policies would be unreachable.
    return "it must be interruptible";
  }
  return nullptr;
}
}  // namespace

void PolicyPipeline::add_policy(Policy policy)
{
  if (!policy.preprocessor || !policy.inference || !policy.postprocessor)
  {
    throw std::invalid_argument(fmt::format("Policy '{}' is missing a stage", policy.name));
  }
  for (const auto & e : entries_)
  {
    if (e.policy.name == policy.name)
    {
      throw std::invalid_argument(fmt::format("Duplicate policy name '{}'", policy.name));
    }
  }
  if (const char * why = why_not_startable(policy); entries_.empty() && why)
  {
    throw std::invalid_argument(
      fmt::format("Policy '{}' is the default one (the first): {}", policy.name, why));
  }
  for (const auto & s : policy.preprocessor->input_stamps())
  {
    // Only a stop takes the policy off the stale input; the reaction is unused without max_age.
    if (s.max_age > 0.0 && !is_stop(s.max_age_on_fault))
    {
      throw std::invalid_argument(
        fmt::format(
          "Policy '{}': input '{}' has max_age_on_fault {}, which keeps the policy running "
          "on the stale input: use hold, damp, safe or error",
          policy.name, s.name, to_string(s.max_age_on_fault)));
    }
  }
  Entry entry;
  entry.inputs = policy.inference->model().inputs;
  entry.outputs = policy.inference->model().outputs;
  entry.policy = std::move(policy);
  entries_.push_back(std::move(entry));
}

std::optional<size_t> PolicyPipeline::startable(const std::string & name, std::string & why) const
{
  const auto it = std::find_if(
    entries_.begin(), entries_.end(), [&](const Entry & e) { return e.policy.name == name; });
  if (it == entries_.end())
  {
    why = fmt::format("Unknown policy '{}'. Available: {}", name, fmt::join(policy_names(), " "));
    return std::nullopt;
  }
  if (const char * reason = why_not_startable(it->policy))
  {
    why = fmt::format("Policy '{}' cannot start: {}", name, reason);
    return std::nullopt;
  }
  return static_cast<size_t>(it - entries_.begin());
}

bool PolicyPipeline::request_switch(const std::string & name, std::string & message)
{
  if (const char * reason = held_.load())
  {
    message = fmt::format("Not switching: {}", reason);
    return false;
  }
  const auto it = std::find_if(
    entries_.begin(), entries_.end(), [&](const Entry & e) { return e.policy.name == name; });
  if (it == entries_.end())
  {
    message =
      fmt::format("Unknown policy '{}'. Available: {}", name, fmt::join(policy_names(), " "));
    return false;
  }
  // First one wins, like the max_steps return in step(): a pending switch (a request already
  // answered, or that return) is never overwritten, so every accepted request runs. Checked
  // before "already active": the active policy is not the one that runs next then.
  const auto refuse_pending = [&](int pending)
  {
    message = fmt::format(
      "A switch to policy '{}' is already pending, retry once it is applied",
      entries_[static_cast<size_t>(pending)].policy.name);
    return false;
  };
  if (const int pending = requested_.load(); pending >= 0)
  {
    return refuse_pending(pending);
  }
  // The policy that runs next: the restarted one once a pending restart() applies.
  const int restart_to = restart_to_.load();
  const auto & active =
    entries_[restart_to >= 0 ? static_cast<size_t>(restart_to) : active_.load()].policy;
  // Already running: nothing to do, and activating it again would reset its state (history).
  if (&active == &it->policy)
  {
    message = fmt::format("Policy '{}' is already active", name);
    return true;
  }
  if (!active.interruptible)
  {
    message = fmt::format("Active policy '{}' is not interruptible", active.name);
    return false;
  }
  // Again atomically: another request may have been stored since the check above.
  int pending = -1;
  if (!requested_.compare_exchange_strong(pending, static_cast<int>(it - entries_.begin())))
  {
    return refuse_pending(pending);
  }
  message = fmt::format("Switching to policy '{}'", name);
  return true;
}

PolicyPipeline::Status PolicyPipeline::step(const DataStore & state, DataStore & commands)
{
  if (entries_.empty())
  {
    error_ = "no policy loaded";
    return Status::ERROR;
  }
  const int restart_to = restart_to_.exchange(-1);
  const bool restart_applied = restart_to >= 0;
  if (restart_applied)
  {
    for (auto & entry : entries_)
    {
      entry.needs_clear = true;
    }
    return_to_ = static_cast<size_t>(restart_to);
    active_.store(return_to_);
    needs_activate_ = true;
  }
  if (const int req = requested_.exchange(-1); req >= 0)
  {
    // A policy with max_steps is a temporary excursion: remember the one it interrupted, unless
    // that one was itself an excursion (motion to motion keeps the original target).
    const size_t previous = active_.load();
    if (entries_[previous].policy.max_steps <= 0 && !restart_applied)
    {
      return_to_ = previous;
    }
    active_.store(static_cast<size_t>(req));
    needs_activate_ = true;
  }
  auto & e = entries_[active_.load()];
  for (auto & other : entries_)
  {
    if (&other != &e)
    {
      other.policy.preprocessor->observe(state, other.outputs);
    }
  }
  if (e.needs_clear)
  {
    for (auto & [name, t] : e.outputs)
    {
      std::fill(t.data.begin(), t.data.end(), 0.0F);
    }
    e.policy.preprocessor->clear();
    e.needs_clear = false;
  }
  if (needs_activate_)
  {
    e.policy.preprocessor->activate();
    e.policy.postprocessor->activate();
    steps_ = 0;
    needs_activate_ = false;
  }

  stage_times_ = StageTimes();
  using Clock = std::chrono::steady_clock;
  const auto us_since = [](Clock::time_point t)
  { return std::chrono::duration<double, std::micro>(Clock::now() - t).count(); };
  auto start = Clock::now();
  const bool ready = e.policy.preprocessor->compute(state, e.outputs, e.inputs);
  stage_times_.preprocessor_us = us_since(start);
  if (!ready)
  {
    return Status::WAITING_FOR_DATA;
  }
  observation_stamp_ = 0.0;
  for (const auto & s : e.policy.preprocessor->input_stamps())
  {
    if (
      !s.from_previous_outputs && !s.user_command && s.stamp > 0.0 &&
      (observation_stamp_ <= 0.0 || s.stamp < observation_stamp_))
    {
      observation_stamp_ = s.stamp;
    }
  }
  start = Clock::now();
  const bool ran = e.policy.inference->run(e.inputs, e.outputs);
  stage_times_.inference_us = us_since(start);
  if (!ran)
  {
    error_ = fmt::format("policy '{}': inference failed", e.policy.name);
    return Status::ERROR;
  }
  // A diverged model must not command the robot: NaN would go through every comparison below.
  for (const auto & [name, t] : e.outputs)
  {
    for (const float v : t.data)
    {
      if (!std::isfinite(v))
      {
        // ponytail: formats (allocates) on the failure path only, which ends the control.
        error_ = fmt::format("policy '{}': model output '{}' is not finite", e.policy.name, name);
        return Status::ERROR;
      }
    }
  }
  start = Clock::now();
  const bool written = e.policy.postprocessor->compute(e.outputs, observation_stamp_, commands);
  stage_times_.postprocessor_us = us_since(start);
  if (!written)
  {
    error_ = fmt::format("policy '{}': postprocessor failed", e.policy.name);
    return Status::ERROR;
  }

  ++steps_;
  if (e.policy.max_steps > 0 && steps_ >= e.policy.max_steps)
  {
    // Bypasses request_switch() on purpose: the interruptible check must not block the return.
    // Only when nothing is pending: a switch accepted (and answered) during this step wins.
    int none = -1;
    requested_.compare_exchange_strong(none, static_cast<int>(return_to_));
  }
  return Status::OK;
}

std::vector<std::string> PolicyPipeline::policy_names() const
{
  std::vector<std::string> names;
  for (const auto & e : entries_)
  {
    names.push_back(e.policy.name);
  }
  return names;
}

}  // namespace policy_framework
