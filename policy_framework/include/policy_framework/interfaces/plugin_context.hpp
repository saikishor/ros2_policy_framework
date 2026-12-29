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

#ifndef POLICY_FRAMEWORK__INTERFACES__PLUGIN_CONTEXT_HPP_
#define POLICY_FRAMEWORK__INTERFACES__PLUGIN_CONTEXT_HPP_

#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "policy_framework/core/data_store.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

/// @file plugin_context.hpp
/// @brief What a plugin is configured with (PluginContext), its parameters and the CommandGate.

namespace policy_framework
{

class Kinematics;
class TopicCache;

/// What a plugin needs to configure itself.
struct PluginContext
{
  /// Node of the runner (standalone node or controller), used for parameters, topics, timers.
  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  /// Name of the policy, source, executor or term; plugin parameters live under `<name>.`.
  std::string name;
  /// Whole-body kinematics (null unless `kinematics.enabled`). The policy stages and their
  /// observation terms get the model of the state the policy step reads, updated before every
  /// step; the safety checks get the host's model; input sources and executors get none.
  std::shared_ptr<Kinematics> kinematics = nullptr;
  /// State entry that is 0 while user commands must be ignored (see CommandGate); empty: none.
  std::string safety_entry = "";
  /// The host's shared topic subscriptions, latched before every policy step: a topic
  /// observation term reads its topic from it (see TopicTerm); null: its own subscription.
  std::shared_ptr<TopicCache> topics = nullptr;
};

/**
 * @brief State entry that the host sets above 0 while a fault with the NEUTRAL_COMMANDS
 *        reaction is active (see CommandGate). Registered and written by the runner itself, so
 *        neither an input source nor a state interface provides it.
 */
inline constexpr char kNeutralCommandsEntry[] = "policy_framework/neutral_commands";

/**
 * @brief Whether user commands (a velocity command, a motion reference...) may be used now.
 *
 * With the host parameter `safety_entry` set (e.g. `rl_safety_controller/safe`, a state
 * interface in the controller), commands are only accepted while that state entry was received
 * and is greater than 0. Independently of it, commands are refused while the host sets
 * kNeutralCommandsEntry above 0 (a NEUTRAL_COMMANDS fault reaction), and accepted again as soon
 * as it clears it. Plugins that feed user commands to a policy check open() and use their
 * neutral command (e.g. zero velocity) while it is false; the policy itself keeps running.
 */
class CommandGate
{
public:
  CommandGate() = default;
  explicit CommandGate(const PluginContext & ctx) : name_(ctx.safety_entry) {}

  /// Real-time safe after the first call (which looks the entries up in @p state).
  bool open(const DataStore & state)
  {
    if (!resolved_)
    {
      if (!name_.empty())
      {
        index_ = state.find(name_);
      }
      neutral_index_ = state.find(kNeutralCommandsEntry);
      resolved_ = true;
    }
    if (neutral_index_ && state.received(*neutral_index_) && state.get(*neutral_index_) > 0.0)
    {
      return false;
    }
    if (name_.empty())
    {
      return true;
    }
    return index_ && state.received(*index_) && state.get(*index_) > 0.0;
  }

private:
  std::string name_;
  std::optional<size_t> index_;
  std::optional<size_t> neutral_index_;
  bool resolved_ = false;
};

/**
 * @brief Declare (when not declared yet) and return the plugin parameter `<ctx.name>.<param>`.
 *
 * Several policies can share a plugin type, and the node and the controller both re-run
 * configuration, hence the "declare once" semantics.
 */
template <typename T>
T get_parameter(const PluginContext & ctx, const std::string & param, const T & default_value)
{
  const auto full = ctx.name + "." + param;
  if (!ctx.node->has_parameter(full))
  {
    ctx.node->declare_parameter<T>(full, default_value);
  }
  return ctx.node->get_parameter(full).template get_value<T>();
}

/// get_parameter() of a double, default 0. @throws std::runtime_error when it is not finite.
inline double finite_parameter(const PluginContext & ctx, const std::string & param)
{
  const double value = get_parameter<double>(ctx, param, 0.0);
  if (!std::isfinite(value))
  {
    throw std::runtime_error(ctx.name + "." + param + " is not finite");
  }
  return value;
}

/// Host parameter group `joint_position_offset.<joint>`, see joint_position_offset().
inline constexpr char kJointPositionOffset[] = "joint_position_offset";

/**
 * @brief Error of the encoder zero of @p joint on this robot: the host parameter
 *        `joint_position_offset.<joint>`, encoder reading minus true position (rad, m).
 *
 * State entries hold the reading. A plugin that compares one with a true position (of the model,
 * of a motion) removes the offset from it, and adds it to a position reference it commands. A PD
 * law needs neither: its reference and its measurement have the same error. Declares the
 * parameter: call it while configuring.
 * @return The offset, 0 when not set.
 * @throws std::runtime_error when it is not finite.
 */
inline double joint_position_offset(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & joint)
{
  return finite_parameter({node, kJointPositionOffset}, joint);
}

/// @return The keys of the parameter overrides `<group>.<key>`, declared or not.
inline std::vector<std::string> override_keys(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & group)
{
  const auto prefix = group + ".";
  std::vector<std::string> keys;
  for (const auto & [param, value] :
       node->get_node_parameters_interface()->get_parameter_overrides())
  {
    if (param.rfind(prefix, 0) == 0)
    {
      keys.push_back(param.substr(prefix.size()));
    }
  }
  return keys;
}

/**
 * @brief Find a parameter override `<ctx.name>.<group>.<key>` whose key is none of @p known.
 *
 * For per-name parameters (per joint, component, term...) that a plugin can only declare once
 * it knows the names, in configure(): an undeclared one, a typo, would be ignored silently.
 * Only the overrides list undeclared parameters.
 * @param nested The parameters are under the names, `<known>.<param>` (names may then contain
 *        dots); false: the key is the name itself.
 * @return The full name of the first such parameter, if any; the caller refuses it.
 */
inline std::optional<std::string> unknown_parameter(
  const PluginContext & ctx, const std::string & group, const std::vector<std::string> & known,
  bool nested = false)
{
  const auto full_group = ctx.name + "." + group;
  for (const auto & key : override_keys(ctx.node, full_group))
  {
    const bool found = std::any_of(
      known.begin(), known.end(), [&](const std::string & name)
      { return nested ? key.rfind(name + ".", 0) == 0 : key == name; });
    if (!found)
    {
      return full_group + "." + key;
    }
  }
  return std::nullopt;
}

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__INTERFACES__PLUGIN_CONTEXT_HPP_
