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

#include "policy_framework/plugins/stages/generic_stages.hpp"

#include <fmt/format.h>
#include <stdexcept>
#include <string>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "policy_framework/concat_preprocessor_parameters.hpp"
#include "policy_framework/split_postprocessor_parameters.hpp"

namespace policy_framework
{
namespace
{

/// Register @p entries in @p store, checking they match the size of @p tensor in @p tensors.
std::vector<size_t> register_entries(
  const TensorMap & tensors, const std::string & tensor, const std::vector<std::string> & entries,
  DataStore & store)
{
  const auto it = tensors.find(tensor);
  if (it == tensors.end())
  {
    throw std::runtime_error(fmt::format("Model has no tensor '{}'", tensor));
  }
  if (it->second.data.size() != entries.size())
  {
    throw std::runtime_error(
      fmt::format(
        "Tensor '{}' has {} values but {} entries are configured", tensor, it->second.data.size(),
        entries.size()));
  }
  std::vector<size_t> indices;
  for (const auto & e : entries)
  {
    indices.push_back(store.add(e));
  }
  return indices;
}

}  // namespace

void ConcatPreprocessor::configure(
  const PluginContext & ctx, const ModelInfo & model, DataStore & state)
{
  const auto params = concat_preprocessor::ParamListener(ctx.node, ctx.name).get_params();
  tensor_ = params.input_tensor;
  const auto & entries = params.input_entries;
  indices_ = register_entries(model.inputs, tensor_, entries, state);
  stamps_.clear();
  for (const auto & e : entries)
  {
    stamps_.push_back({e, 0.0});
  }
}

bool ConcatPreprocessor::compute(const DataStore & state, const TensorMap &, TensorMap & inputs)
{
  if (!state.all_received(indices_))
  {
    return false;
  }
  auto & data = inputs.at(tensor_).data;
  for (size_t i = 0; i < indices_.size(); ++i)
  {
    data[i] = static_cast<float>(state.get(indices_[i]));
    stamps_[i].stamp = state.stamp(indices_[i]);
  }
  return true;
}

void SplitPostprocessor::configure(
  const PluginContext & ctx, const ModelInfo & model, DataStore & commands)
{
  const auto params = split_postprocessor::ParamListener(ctx.node, ctx.name).get_params();
  tensor_ = params.output_tensor;
  indices_ = register_entries(model.outputs, tensor_, params.output_entries, commands);
}

bool SplitPostprocessor::compute(const TensorMap & outputs, double stamp, DataStore & commands)
{
  const auto & data = outputs.at(tensor_).data;
  for (size_t i = 0; i < indices_.size(); ++i)
  {
    commands.set(indices_[i], data[i], stamp);
  }
  return true;
}

}  // namespace policy_framework

PLUGINLIB_EXPORT_CLASS(policy_framework::ConcatPreprocessor, policy_framework::Preprocessor)
PLUGINLIB_EXPORT_CLASS(policy_framework::SplitPostprocessor, policy_framework::Postprocessor)
