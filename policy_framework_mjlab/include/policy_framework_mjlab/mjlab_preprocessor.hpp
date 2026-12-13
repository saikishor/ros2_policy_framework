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

#ifndef POLICY_FRAMEWORK_MJLAB__MJLAB_PREPROCESSOR_HPP_
#define POLICY_FRAMEWORK_MJLAB__MJLAB_PREPROCESSOR_HPP_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "pluginlib/class_loader.hpp"
#include "policy_framework/interfaces/observation_term.hpp"
#include "policy_framework/plugin_interfaces.hpp"
#include "policy_framework_mjlab/extra_inputs.hpp"

namespace policy_framework_mjlab
{

/**
 * @brief Gravity (0, 0, -1) of the world frame expressed in the body frame of orientation
 *        (w, x, y, z) (normalized here), i.e. mjlab's `projected_gravity`.
 */
void projected_gravity(double w, double x, double y, double z, float out[3]);

/**
 * @brief Builds the observation of an mjlab policy from the ONNX metadata
 *        (`observation_names`, `joint_names`, `default_joint_pos`, `command_names`).
 *
 * Observation terms (in `observation_names` order), read from these state entries:
 * - `base_ang_vel`: `<imu_name>/angular_velocity.{x,y,z}`
 * - `base_lin_acc`: `<imu_name>/linear_acceleration.{x,y,z}`
 * - `imu_projected_gravity` (or `projected_gravity`): from `<imu_name>/orientation.{w,x,y,z}`
 * - `base_lin_vel`: `<odometry_name>/linear.{x,y,z}`
 * - `joint_pos`: `<joint>/position` - default_joint_pos, for every metadata joint
 * - `joint_vel`: `<joint>/velocity`
 * - `actions`: the raw (unscaled) `actions` output of the previous step (zero after clear())
 * - `command`: with `command_names` = `motion`, the `joint_pos`,`joint_vel` outputs of the
 *   previous step (the robot joint positions/velocities on the first step after activate());
 *   otherwise a twist `<velocity_command_name>/linear.x`, `linear.y`, `angular.z`.
 *
 * pal_mjlab exports are recognised by their extra metadata: `observation_joint_names` (the
 * joints of `joint_pos` / `joint_vel`, a subset of `joint_names`), `observation_terms_dim`
 * (checked against the terms) and `observation_terms_history_length`; their terms
 * `imu_ang_vel` and `velocity_command` are `base_ang_vel` and the twist `command` above.
 * Exports with a `goal_root_body` observe that link as their base, wherever the IMU is mounted
 * (parameter `imu_frame`, its URDF link; needs `kinematics.enabled`):
 * - `base_ang_vel`: the angular velocity of the base, in its axes (BaseFromImu)
 * - `base_projected_gravity`: gravity in the base frame
 *
 * History: each term is laid out as its own block, oldest first and newest last (matching
 * mjlab's per-term history with flattening). Its length is the term's
 * `observation_terms_history_length` (0, mjlab's "no history", counts as 1); without that
 * metadata, the same for every term: the
 * input size divided by the single observation size. As mjlab's CircularBuffer does, the first step
 * after clear() (first activation, host restart) back-fills the whole history with the current
 * value. The history is kept when the policy is switched away and back (activate() only) and,
 * like pal_policy_deployer, keeps following the robot while another policy is active
 * (observe()), so the policy resumes with the real recent past. Back-filling a single frame
 * of a dynamic state instead (e.g. a jump landing) made history-3 policies fall in simulation.
 *
 * Term plugins: with `<policy>.terms.<term>.type` set, the term is a
 * policy_framework::ObservationTerm plugin of that class (parameters under
 * `<policy>.terms.<term>.`) instead of the built-in one. This replaces a built-in term (e.g.
 * `command` from a topic with policy_framework_mjlab/TwistCommandTerm) or adds a term the list
 * above does not know. History and layout apply to plugin terms as to built-in ones; the cycle
 * is skipped while a plugin term is not ready().
 *
 * Input terms (parameter `input_terms`): term plugins that are not part of the observation
 * but fill a model input of their own, `terms.<term>.input` (default: the term name), e.g. a
 * camera image (policy_framework/ImageTerm) for an `image [1, 3, H, W]` input. The input holds
 * as many frames of the term as fit (its size divided by the term size), oldest first, with the
 * same back-filling and observe() as the observation history. They count in ready(),
 * history_length() and input_stamps() (after the observation terms, in `input_terms` order).
 *
 * input_stamps(): one per term, in `observation_names` order, then the input terms. A state store
 * term has the oldest stamp of its entries, a plugin term the stamp it returns. `actions` and the
 * motion command fed back from the outputs derive from the previous observation, so they have its
 * stamp (the oldest of its other terms; 0 before the first step after clear()).
 *
 * If the model has a `time_step` input it receives the number of steps since activate(); the
 * motion command is re-seeded from the robot state after activate().
 *
 * Every other model input (not one of an input term) is filled by an ExtraInput (see
 * ExtraInputs): built in, `time_step`
 * (the steps since reset()); any input with `<policy>.extra_inputs.<input>.type` set, that
 * ExtraInput plugin (e.g. DoubleParameterInput for a runtime parameter). Others fail the
 * configuration unless `unknown_extra_inputs` is `ignore`.
 *
 * Parameters (under `<policy>.`): `imu_name` (default `imu`), `imu_frame`, `velocity_command_name`
 * (default `cmd_vel`), `odometry_name` (default `odom`), `observation_input` (default `obs`),
 * `unknown_extra_inputs` (default `error`), `input_terms` (default none).
 */
class MjlabPreprocessor : public policy_framework::Preprocessor
{
public:
  /// @throws std::runtime_error on missing metadata, unknown term or size mismatch, or a
  ///         `terms.<term>.*` / `extra_inputs.<input>.*` parameter of no term or input of the
  ///         model.
  void configure(
    const policy_framework::PluginContext & ctx, const policy_framework::ModelInfo & model,
    policy_framework::DataStore & state) override;
  void clear() override;
  void activate() override;
  bool compute(
    const policy_framework::DataStore & state, const policy_framework::TensorMap & last_outputs,
    policy_framework::TensorMap & inputs) override;
  /// Pushes the current values into the history, once it was started by a compute().
  void observe(
    const policy_framework::DataStore & state,
    const policy_framework::TensorMap & last_outputs) override;
  const policy_framework::InputStamps & input_stamps() const override { return stamps_; }
  /// @return The observation terms (by `observation_names` name) and the extra model inputs
  ///         (by input name) that are not ready() yet, in that order.
  std::vector<std::string> missing_inputs(const policy_framework::DataStore & state) const override;

  /// @return Frames of the term with the longest history in the model input. Valid after
  ///         configure().
  size_t history_length() const { return history_length_; }

private:
  struct Term
  {
    std::shared_ptr<policy_framework::ObservationTerm> term;  ///< Built-in or plugin.
    size_t dim = 0;
    std::vector<float> history;  ///< history_length * dim values, oldest first.
    std::string input;           ///< Model input of an input term; empty: part of the observation.
  };

  /// @return true when every input of every term is available.
  bool ready(const policy_framework::DataStore & state) const;
  /// Append the current value of every term to its history (and record the stamps).
  void push(
    const policy_framework::DataStore & state, const policy_framework::TensorMap & last_outputs);

  // Declared before terms_ so that it outlives the plugin instances.
  std::unique_ptr<pluginlib::ClassLoader<policy_framework::ObservationTerm>> term_loader_;
  std::vector<Term> terms_;
  size_t history_length_ = 1;
  std::string obs_input_;
  ExtraInputs extra_inputs_;  ///< Every model input but obs_input_.
  // Control-cycle state.
  bool history_filled_ = false;
  policy_framework::InputStamps stamps_;
  double prev_obs_stamp_ = 0.0;  ///< Oldest input stamp of the previous step, 0 after clear().
};

}  // namespace policy_framework_mjlab

#endif  // POLICY_FRAMEWORK_MJLAB__MJLAB_PREPROCESSOR_HPP_
