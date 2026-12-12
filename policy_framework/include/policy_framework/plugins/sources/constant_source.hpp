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

#ifndef POLICY_FRAMEWORK__PLUGINS__SOURCES__CONSTANT_SOURCE_HPP_
#define POLICY_FRAMEWORK__PLUGINS__SOURCES__CONSTANT_SOURCE_HPP_

#include <optional>
#include <string>
#include <vector>

#include "policy_framework/plugin_interfaces.hpp"

namespace policy_framework
{

/**
 * @brief Writes fixed values to state entries on every cycle.
 *
 * Feeds a policy entries the robot does not have, e.g. the joints of a policy trained on a
 * robot with more joints: `pelvis_1_joint/position` and `pelvis_1_joint/velocity` held at 0 let
 * a policy trained with an actuated pelvis run on a robot without one. As for any input source,
 * the controller does not claim the entries it provides as state interfaces.
 *
 * Parameters (under `<name>.`):
 * - `entries` (string array, required, unique): state entry names.
 * - `values` (double array, required): one value per entry.
 *
 * The values are stamped with the time of each read(), so they never count as stale.
 */
class ConstantSource : public InputSource
{
public:
  /// @throws std::runtime_error when `entries` is empty or `values` has another size.
  void configure(const PluginContext & ctx) override;
  bool provides(const std::string & name) const override;
  /// Write the values to the entries registered in @p state, stamped @p now. Real-time safe.
  void read(DataStore & state, double now) override;
  /// @return The time of the latest read(), 0 before any.
  double receive_time() override { return last_read_; }

private:
  std::vector<std::string> entries_;
  std::vector<double> values_;
  // Store index per entry, resolved on the first read() (entries are registered while the
  // policies configure, after the sources).
  std::vector<std::optional<size_t>> indices_;
  bool resolved_ = false;
  double last_read_ = 0.0;
};

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__PLUGINS__SOURCES__CONSTANT_SOURCE_HPP_
