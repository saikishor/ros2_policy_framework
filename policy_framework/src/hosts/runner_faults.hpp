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

#ifndef HOSTS__RUNNER_FAULTS_HPP_
#define HOSTS__RUNNER_FAULTS_HPP_

#include <optional>
#include <string>
#include <vector>

#include "policy_framework/interfaces/safety_check.hpp"
#include "policy_framework/interfaces/types.hpp"

// Fault helpers of PolicyRunner, internal: not installed, tested on their own.

namespace policy_framework
{

/**
 * @return The index in @p stamps of the stale input (received longer ago than its max_age)
 *         with the most severe reaction; nothing when none is. An input that never received
 *         anything, or without a max_age, is not checked.
 * @param stale Set to the index of every stale input, in the order of @p stamps (keeps its
 *        capacity: no allocation once it holds them all).
 */
std::optional<size_t> stale_inputs(
  const InputStamps & stamps, double now, std::vector<size_t> & stale);

/// @return The reason of a fault for the inputs @p stale of @p stamps (see stale_inputs()),
///         of the policy @p policy at @p now: every one of them with its age.
std::string stale_inputs_reason(
  const InputStamps & stamps, const std::vector<size_t> & stale, const std::string & policy,
  double now);

/**
 * @return The reaction of a failed @p verdict: the one it asks for when @p declared has it,
 *         ERROR when it does not, @p configured when it asks for none.
 */
FaultReaction reaction_of(
  const SafetyCheck::Verdict & verdict, FaultReaction configured,
  const std::vector<FaultReaction> & declared);

}  // namespace policy_framework

#endif  // HOSTS__RUNNER_FAULTS_HPP_
