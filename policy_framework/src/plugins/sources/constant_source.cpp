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

#include "policy_framework/plugins/sources/constant_source.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <stdexcept>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "policy_framework/constant_source_parameters.hpp"

namespace policy_framework
{

void ConstantSource::configure(const PluginContext & ctx)
{
  const auto params = constant_source::ParamListener(ctx.node, ctx.name).get_params();
  if (params.values.size() != params.entries.size())
  {
    throw std::runtime_error(
      fmt::format(
        "{}: {} values for {} entries", ctx.name, params.values.size(), params.entries.size()));
  }
  entries_ = params.entries;
  values_ = params.values;
  indices_.clear();
  resolved_ = false;
  last_read_ = 0.0;
}

bool ConstantSource::provides(const std::string & name) const
{
  return std::find(entries_.begin(), entries_.end(), name) != entries_.end();
}

void ConstantSource::read(DataStore & state, double now)
{
  if (!resolved_)
  {
    // Once: every entry is registered before the first cycle.
    indices_.clear();
    for (const auto & e : entries_)
    {
      indices_.push_back(state.find(e));
    }
    resolved_ = true;
  }
  for (size_t i = 0; i < entries_.size(); ++i)
  {
    if (indices_[i])
    {
      state.set(*indices_[i], values_[i], now);
    }
  }
  last_read_ = now;
}

}  // namespace policy_framework

PLUGINLIB_EXPORT_CLASS(policy_framework::ConstantSource, policy_framework::InputSource)
