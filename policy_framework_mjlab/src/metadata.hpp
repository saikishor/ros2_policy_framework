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

#ifndef METADATA_HPP_
#define METADATA_HPP_

#include <fmt/format.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "policy_framework/interfaces/plugin_context.hpp"

namespace policy_framework_mjlab
{

/// Split a comma separated mjlab metadata value.
inline std::vector<std::string> split(const std::string & s)
{
  std::vector<std::string> out;
  std::stringstream ss(s);
  std::string token;
  while (std::getline(ss, token, ','))
  {
    out.push_back(token);
  }
  return out;
}

/// Parse a comma separated list of numbers. @throws std::invalid_argument on bad numbers.
inline std::vector<double> parse_doubles(const std::string & s)
{
  std::vector<double> out;
  for (const auto & t : split(s))
  {
    out.push_back(std::stod(t));
  }
  return out;
}

/// @return metadata[key]. @throws std::runtime_error when missing.
inline const std::string & require(
  const std::map<std::string, std::string> & metadata, const std::string & key)
{
  const auto it = metadata.find(key);
  if (it == metadata.end())
  {
    throw std::runtime_error(fmt::format("Model metadata has no '{}'", key));
  }
  return it->second;
}

/// Metadata `joint_names` and their `default_joint_pos`.
struct Joints
{
  std::vector<std::string> names;
  std::vector<double> defaults;
};

/// @return The model joints. @throws std::runtime_error when missing or the sizes differ.
inline Joints joints(const std::map<std::string, std::string> & metadata)
{
  Joints j{
    split(require(metadata, "joint_names")), parse_doubles(require(metadata, "default_joint_pos"))};
  if (j.defaults.size() != j.names.size())
  {
    throw std::runtime_error("default_joint_pos and joint_names sizes differ");
  }
  return j;
}

/**
 * @return The joints listed in metadata[key] (a subset of `joint_names`, e.g. pal_mjlab's
 *         `observation_joint_names`) with their defaults; every model joint when there is no
 *         such key.
 * @throws std::runtime_error when a listed joint is not a model joint.
 */
inline Joints joints(const std::map<std::string, std::string> & metadata, const std::string & key)
{
  const auto all = joints(metadata);
  const auto it = metadata.find(key);
  if (it == metadata.end())
  {
    return all;
  }
  Joints subset;
  for (const auto & name : split(it->second))
  {
    const auto pos = std::find(all.names.begin(), all.names.end(), name);
    if (pos == all.names.end())
    {
      throw std::runtime_error(
        fmt::format("Model metadata '{}' has unknown joint '{}'", key, name));
    }
    subset.names.push_back(name);
    subset.defaults.push_back(all.defaults[static_cast<size_t>(pos - all.names.begin())]);
  }
  return subset;
}

/**
 * Correct default joint positions for the joints whose encoder zero is wrong on this robot, and
 * log every corrected one: the offsets are only right on the robot they were measured on.
 * Both stages of a policy read them from the same parameters, so that they cannot disagree.
 * @param names Joints of @p defaults.
 * @param defaults Default position of each of @p names; its offset is added.
 * @param use What the defaults are for, in the log.
 * @return Offset (encoder reading minus true position) of each of @p names: the one of the robot,
 *         `joint_position_offset.<joint>`, plus the one of the policy,
 *         `<policy>.default_joint_pos_offset.<joint>` (both default 0).
 * @throws std::runtime_error on an offset of the policy for a joint that is not a model joint, or
 *         on an offset that is not finite.
 */
inline std::vector<double> apply_default_joint_pos_offsets(
  const policy_framework::PluginContext & ctx, const std::map<std::string, std::string> & metadata,
  const std::vector<std::string> & names, std::vector<double> & defaults, const std::string & use)
{
  const std::string group = "default_joint_pos_offset";
  // Checked against every model joint: each stage uses only some of them.
  if (
    const auto param =
      policy_framework::unknown_parameter(ctx, group, split(require(metadata, "joint_names"))))
  {
    throw std::runtime_error(fmt::format("{}: not a joint of the model", *param));
  }
  std::vector<double> offsets;
  for (size_t i = 0; i < names.size(); ++i)
  {
    const double robot = policy_framework::joint_position_offset(ctx.node, names[i]);
    const double policy = policy_framework::finite_parameter(ctx, group + "." + names[i]);
    const double offset = robot + policy;
    offsets.push_back(offset);
    if (std::abs(robot) > 0.0 || std::abs(policy) > 0.0)
    {
      RCLCPP_WARN(
        ctx.node->get_logger().get_child(ctx.name), "%s",
        fmt::format(
          "{} of {}: default position {:.4f} corrected to {:.4f} ({} {:+.4f}, {} {:+.4f})", use,
          names[i], defaults[i], defaults[i] + offset, policy_framework::kJointPositionOffset,
          robot, group, policy)
          .c_str());
      defaults[i] += offset;
    }
  }
  return offsets;
}

/**
 * @param min Smallest accepted count.
 * @return metadata[key] as @p size counts (pal_mjlab writes them as "3.000").
 * @throws std::runtime_error on another size or a value that is not an integer >= @p min.
 */
inline std::vector<size_t> parse_counts(
  const std::map<std::string, std::string> & metadata, const std::string & key, size_t size,
  size_t min = 1)
{
  std::vector<size_t> out;
  for (const double v : parse_doubles(require(metadata, key)))
  {
    if (v < static_cast<double>(min) || std::trunc(v) < v)
    {
      throw std::runtime_error(
        fmt::format("Model metadata '{}' must hold integers >= {}", key, min));
    }
    out.push_back(static_cast<size_t>(v));
  }
  if (out.size() != size)
  {
    throw std::runtime_error(
      fmt::format("Model metadata '{}' has {} values, expected {}", key, out.size(), size));
  }
  return out;
}

}  // namespace policy_framework_mjlab

#endif  // METADATA_HPP_
