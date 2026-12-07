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

#include "policy_framework/plugins/executors/interface_executors.hpp"

#include "core/entry_name.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <fmt/format.h>
#include <fmt/ranges.h>

#include "pluginlib/class_list_macros.hpp"
#include "policy_framework/pd_effort_executor_parameters.hpp"
#include "policy_framework/reference_interface_executor_parameters.hpp"

namespace policy_framework
{

namespace
{

/// Value of a received, finite entry.
std::optional<double> valid(const DataStore & store, size_t i)
{
  if (!store.received(i)) {return std::nullopt;}
  const double v = store.get(i);
  return std::isfinite(v) ? std::optional<double>(v) : std::nullopt;
}

/**
 * Refuses a `<name>.<key>.<joint>` parameter whose joint is not driven. The values are declared
 * per joint in configure() (the joints may come from the command entries, so
 * generate_parameter_library cannot know the names), and an undeclared one would be ignored: a
 * typo would silently leave the real joint undamped or unclamped.
 */
void check_joint_names(
  const PluginContext & ctx, const std::string & key, const std::vector<std::string> & joints)
{
  const auto prefix = ctx.name + "." + key + ".";
  const auto overrides =
    ctx.node->get_node_parameters_interface()->get_parameter_overrides();
  for (const auto & [name, value] : overrides) {
    if (name.rfind(prefix, 0) != 0) {continue;}
    const auto joint = name.substr(prefix.size());
    if (std::find(joints.begin(), joints.end(), joint) == joints.end()) {
      throw std::runtime_error(
              fmt::format("{}: {} for {}, which is not a driven joint", ctx.name, key, joint));
    }
  }
}

}  // namespace

void PdEffortExecutor::configure(
  const PluginContext & ctx, const DataStore & commands, DataStore & state)
{
  const auto params = pd_effort_executor::ParamListener(ctx.node, ctx.name).get_params();
  auto names = params.joints;
  if (names.empty()) {
    for (const auto & n : commands.names()) {
      if (const auto joint = strip_suffix(n, "/position")) {names.push_back(*joint);}
    }
  }
  // An executor that drives nothing would let the host run the policy without commanding.
  if (names.empty()) {
    throw std::runtime_error(
            fmt::format("{}: no joints, and no <joint>/position command entry", ctx.name));
  }
  const auto & effort = params.effort_interface;
  const auto & kp = params.stiffness;
  const auto & kd = params.damping;
  auto check_size = [&](const std::vector<double> & v, const std::string & what) {
      if (!v.empty() && v.size() != names.size()) {
        throw std::runtime_error(
                fmt::format(
                  "{}: {} has {} values for {} joints", ctx.name, what, v.size(), names.size()));
      }
    };
  check_size(kp, "stiffness");
  check_size(kd, "damping");
  check_joint_names(ctx, "fault_damping", names);
  check_joint_names(ctx, "effort_limits", names);

  joints_.clear();
  interfaces_.clear();
  feedback_.clear();
  for (size_t i = 0; i < names.size(); ++i) {
    const auto & j = names[i];
    const auto ref_pos = commands.find(j + "/position");
    if (!ref_pos) {
      throw std::runtime_error(fmt::format("{}: no command entry {}/position", ctx.name, j));
    }
    Joint joint{*ref_pos, state.add(j + "/position"), state.add(j + "/velocity"),
      commands.find(j + "/velocity"), commands.find(j + "/stiffness"),
      commands.find(j + "/damping")};
    if ((!joint.kp_entry && kp.empty()) || (!joint.kd_entry && kd.empty())) {
      throw std::runtime_error(
              fmt::format(
                "{}: no gains for {} (neither stiffness/damping command entries nor parameters)",
                ctx.name, j));
    }
    joint.has_kp = !kp.empty();
    joint.has_kd = !kd.empty();
    joint.kp = joint.has_kp ? kp[i] : 0.0;
    joint.kd = joint.has_kd ? kd[i] : 0.0;
    auto non_negative = [&](const std::string & key) {
        const double v = get_parameter<double>(ctx, key + "." + j, 0.0);
        if (v < 0.0) {
          throw std::runtime_error(fmt::format("{}: {}.{} is {}, below zero", ctx.name, key, j, v));
        }
        return v;
      };
    joint.limit = non_negative("effort_limits");
    joint.fault_kd = non_negative("fault_damping");
    joints_.push_back(joint);
    interfaces_.push_back(j + "/" + effort);
    feedback_.push_back(j + "/position");
    feedback_.push_back(j + "/velocity");
  }
}

double PdEffortExecutor::effort(
  const Joint & j, std::optional<double> ref, std::optional<double> ref_vel,
  const DataStore & commands, const DataStore & state)
{
  // Gains: the command entry once the policy wrote it, else the parameter if there is one.
  auto gain = [&](const std::optional<size_t> & entry, bool has_param, double param) {
      auto g = entry ? valid(commands, *entry) : std::nullopt;
      return g || !has_param ? g : std::optional<double>(param);
    };
  const auto q = valid(state, j.q);
  const auto dq = valid(state, j.dq);
  const auto kp = gain(j.kp_entry, j.has_kp, j.kp);
  const auto kd = gain(j.kd_entry, j.has_kd, j.kd);
  if (!ref || !q || !dq || !ref_vel || !kp || !kd) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double u = *kp * (*ref - *q) + *kd * (*ref_vel - *dq);
  return j.limit > 0.0 ? std::clamp(u, -j.limit, j.limit) : u;
}

void PdEffortExecutor::write(
  const DataStore & commands, const DataStore & state, std::vector<double> & values)
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    const auto & j = joints_[i];
    values[i] = effort(
      j, valid(commands, j.ref_pos),
      j.ref_vel ? valid(commands, *j.ref_vel) : std::optional<double>(0.0), commands, state);
  }
}

void PdEffortExecutor::write_initial(
  const DataStore & commands, const DataStore & state, std::vector<double> & values, bool start)
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    auto & j = joints_[i];
    if (start || std::isnan(j.hold_q)) {
      j.hold_q = valid(state, j.q).value_or(std::numeric_limits<double>::quiet_NaN());
    }
    values[i] = effort(
      j, std::isnan(j.hold_q) ? std::nullopt : std::optional<double>(j.hold_q), 0.0, commands,
      state);
  }
}

bool PdEffortExecutor::supports_fault_reaction(FaultReaction reaction) const
{
  if (reaction != FaultReaction::DAMP) {return true;}
  return !joints_.empty() && std::all_of(
    joints_.begin(), joints_.end(), [](const Joint & j) {return j.fault_kd > 0.0;});
}

void PdEffortExecutor::fault(
  const DataStore & commands, const DataStore & state, std::vector<double> & values,
  FaultReaction reaction, bool start)
{
  switch (reaction) {
    case FaultReaction::HOLD:
      write_initial(commands, state, values, start);
      // write_initial() leaves a joint it cannot compute unchanged; after a fault that would keep the
      // last effort of the policy applied.
      for (auto & v : values) {
        if (std::isnan(v)) {v = 0.0;}
      }
      return;
    case FaultReaction::DAMP:
      for (size_t i = 0; i < joints_.size(); ++i) {
        const auto & j = joints_[i];
        const auto dq = valid(state, j.dq);
        const double u = dq ? -j.fault_kd * *dq : 0.0;
        values[i] = j.limit > 0.0 ? std::clamp(u, -j.limit, j.limit) : u;
      }
      return;
    case FaultReaction::LOG:  // never called with these two: the host keeps calling write()
    case FaultReaction::NEUTRAL_COMMANDS:
    case FaultReaction::SAFE:
    case FaultReaction::ERROR:
      safe_values(values);
      return;
  }
}

void ReferenceInterfaceExecutor::configure(
  const PluginContext & ctx, const DataStore & commands, DataStore &)
{
  const auto params = reference_interface_executor::ParamListener(ctx.node, ctx.name).get_params();
  const auto & prefix = params.prefix;
  const auto & kinds = params.interfaces;
  entries_.clear();
  interfaces_.clear();
  for (size_t i = 0; i < commands.size(); ++i) {
    const auto & name = commands.names()[i];
    const bool selected = std::any_of(
      kinds.begin(), kinds.end(), [&](const std::string & k) {return strip_suffix(name, "/" + k).has_value();});
    if (!selected) {continue;}
    entries_.push_back(i);
    interfaces_.push_back(prefix.empty() ? name : prefix + "/" + name);
  }
  // E.g. a typo in `interfaces`: the executor would claim and write nothing.
  if (entries_.empty()) {
    throw std::runtime_error(
            fmt::format(
              "{}: no command entry <joint>/<interface> for interfaces [{}]", ctx.name,
              fmt::join(kinds, ", ")));
  }
}

void ReferenceInterfaceExecutor::write(
  const DataStore & commands, const DataStore &, std::vector<double> & values)
{
  for (size_t i = 0; i < entries_.size(); ++i) {
    values[i] = commands.received(entries_[i]) ? commands.get(entries_[i]) :
      std::numeric_limits<double>::quiet_NaN();
  }
}

}  // namespace policy_framework

PLUGINLIB_EXPORT_CLASS(policy_framework::PdEffortExecutor, policy_framework::InterfaceExecutor)
PLUGINLIB_EXPORT_CLASS(
  policy_framework::ReferenceInterfaceExecutor, policy_framework::InterfaceExecutor)
