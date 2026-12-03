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

#ifndef POLICY_FRAMEWORK_MJLAB__MJLAB_POSTPROCESSOR_HPP_
#define POLICY_FRAMEWORK_MJLAB__MJLAB_POSTPROCESSOR_HPP_

#include <memory>
#include <string>
#include <vector>

#include "policy_framework/plugin_interfaces.hpp"
#include "rclcpp/rclcpp.hpp"

namespace policy_framework_mjlab
{

/// Gains of one policy for its gains controller.
struct GainsRequest
{
  std::string policy;
  std::vector<rclcpp::Parameter> gains;
};

/// Sends gains to one controller, latest request wins (shared by the policies of a node).
class GainsSender;

/**
 * @return pid_controller gain parameters `gains.<joint>.p` / `gains.<joint>.d`.
 * @throws std::invalid_argument when the sizes differ or there is no joint.
 */
std::vector<rclcpp::Parameter> make_gain_parameters(
  const std::vector<std::string> & joints, const std::vector<double> & stiffness,
  const std::vector<double> & damping);

/**
 * @brief Converts mjlab actions into joint position references.
 *
 * The actuated joints are the metadata `joint_names` minus the `excluded_joints` parameter
 * (e.g. passive joints of a closed kinematic chain); there must be exactly one per action.
 * For each of them: `<joint>/<position_interface>` = action_scale * action + default_joint_pos,
 * and, unless `velocity_interface` is empty, `<joint>/<velocity_interface>` = 0.
 *
 * pal_mjlab exports name the actuated joints themselves (`action_joint_names`, in action order;
 * `excluded_joints` is then not used) and their offsets (`action_offset`, else their default
 * positions).
 *
 * Gains: when `gains_controller` is set (e.g. `/rl_impedance_controller`), the metadata
 * `joint_stiffness` / `joint_damping` of the policy are sent as that pid_controller's
 * `gains.<joint>.p/.d` parameters every time the policy is activated, from a non real-time
 * timer that retries every 0.5 s until the controller's parameter service is available. When
 * policies are switched faster than that, only the gains of the latest activated policy are
 * sent.
 *
 * With `gains_as_commands` the same gains are also written as command entries
 * `<joint>/stiffness` and `<joint>/damping` on every step, for a PD law in the controller
 * (policy_framework/PdEffortExecutor): gains then follow policy switches with no parameter
 * service involved. They are also the policy's initial commands, known before its first step. Missing metadata gains are then a configuration error.
 *
 * `uncommanded_joints` are actuated joints (they have an action) that get no command entry and
 * no gains, e.g. joints the policy was trained with but the robot does not have: the policy
 * still computes their action, which is ignored, and no executor claims or sends anything for
 * them. Feed their state with a policy_framework/ConstantSource. Each must be an actuated joint.
 *
 * `held_joints` are metadata joints that have gains but no action: joints held by their PD at
 * their default position in training (e.g. the arms of a legs-only policy, which still observes
 * them). The metadata gains are then one per non-excluded joint, held ones included; the
 * actions drive the other non-excluded joints. Each held joint is commanded to its
 * `default_joint_pos` (velocity 0) on every step, with its own gains (sent to the
 * `gains_controller` and/or written as commands). Each must be a non-excluded metadata joint;
 * not supported with `action_joint_names`.
 *
 * Parameters (under `<policy>.`): `excluded_joints` (string array, default empty),
 * `uncommanded_joints` (string array, default empty), `held_joints` (string array, default
 * empty),
 * `position_interface` (default `position`), `velocity_interface` (default `velocity`),
 * `gains_controller` (default empty: gains are not sent), `gains_as_commands` (default
 * false).
 */
class MjlabPostprocessor : public policy_framework::Postprocessor
{
public:
  ~MjlabPostprocessor() override;

  /// @throws std::runtime_error on missing metadata, size mismatch, an uncommanded joint
  ///         that is not actuated, or a held joint that is not a non-excluded metadata joint
  ///         (or any held joint with `action_joint_names`).
  void configure(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo & model,
    policy_framework::DataStore & commands) override;
  /// Real-time safe: only flags the gains to be sent.
  void activate() override;
  /// With `gains_as_commands`: the gains, so that a PD law can hold the robot before the first step.
  void initial_commands(policy_framework::DataStore & commands) override;
  bool compute(
    const policy_framework::TensorMap & outputs, double stamp,
    policy_framework::DataStore & commands) override;

private:
  std::vector<double> scale_, offset_;
  std::vector<size_t> action_idx_;     ///< Action of each commanded joint.
  std::vector<size_t> position_idx_;
  std::vector<size_t> velocity_idx_;      ///< Of the commanded and the held joints.
  std::vector<size_t> held_position_idx_;
  std::vector<double> held_positions_;    ///< Default position of each held joint.
  std::vector<size_t> gain_idx_;       ///< stiffness, damping entries per commanded or held joint.
  std::vector<double> gain_values_;

  GainsRequest gains_request_;
  std::shared_ptr<GainsSender> gains_sender_;
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__MJLAB_POSTPROCESSOR_HPP_
