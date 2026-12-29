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

#ifndef POLICY_FRAMEWORK__HOSTS__POLICY_RUNNER_HPP_
#define POLICY_FRAMEWORK__HOSTS__POLICY_RUNNER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "pluginlib/class_loader.hpp"
#include "policy_framework/core/data_store.hpp"
#include "policy_framework/core/kinematics.hpp"
#include "policy_framework/core/policy_pipeline.hpp"
#include "policy_framework/core/safety_monitor.hpp"
#include "policy_framework/plugin_interfaces.hpp"
#include "policy_framework_msgs/msg/active_policies.hpp"
#include "policy_framework_msgs/msg/safety_status_array.hpp"
#include "policy_framework_msgs/srv/list_policies.hpp"
#include "policy_framework_msgs/srv/switch_policy.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace policy_runner
{
struct Params;  // generated from the parameters, kept out of this header
class ParamListener;
}  // namespace policy_runner

namespace policy_framework
{

/**
 * @brief Everything a policy host (standalone node or ros2_control controller) needs: loads the
 *        plugins from parameters, owns the stores, serves `~/switch_policy` (refused
 *        between deactivate() and restart(), and while a stop is latched),
 *        `~/list_policies` (the loaded policies, policy_framework_msgs/srv/ListPolicies) and
 *        `~/reset_safety` (std_srvs/srv/Trigger, see apply_safety_reset()),
 *        publishes `~/active_policies` and runs the cycle.
 *
 * `~/active_policies` (policy_framework_msgs/msg/ActivePolicies, latched: transient local,
 * depth 1) holds the policy step() runs. It is published by step() when the active policy
 * changes, so first by the first step() after configure; it keeps its last value while no
 * step() runs (inactive host, latched fault).
 *
 * Parameters:
 * - `sources` (string array): input source names; each needs `<source>.type` (plugin class),
 *   and may have `<source>.max_age` (seconds, default 0: off): a fault, with the reaction
 *   `<source>.max_age_on_fault` (default `error`), when its latest message arrived longer ago.
 * - `policies` (string array, required): policy names; the first one is the default.
 * - `activation_policy` (string, default empty: the default policy) and `resume_last_policy`
 *   (bool, default false): the policy restart() starts, see there. Not read-only.
 *   Per policy:
 *   - `<policy>.preprocessor` (plugin class, required)
 *   - `<policy>.inference` (plugin class, default `policy_framework/OnnxInference`)
 *   - `<policy>.postprocessor` (plugin class, required)
 *   - `<policy>.max_steps` (int, default 0): > 0 returns to the policy that was running before it
 * after N steps.
 *   - `<policy>.interruptible` (bool, default true)
 *   plus the parameters of each of its plugins, also under `<policy>.`.
 * - `safety_entry` (string, default empty): state entry that is 0 while user commands must be
 *   ignored (see CommandGate), registered here and handed to the plugins.
 * - `safety.*`: the checks of a SafetyMonitor, all off by default (`max_tilt` with `imu`,
 *   `joint_position_limits` with `position_margin`, `max_input_age`), each with its reaction
 *   (`tilt_on_fault`, `joint_position_on_fault`, `input_age_on_fault`, default `error`; see
 *   FaultReaction for the names and their order).
 * - `safety_checks` (string array): SafetyCheck plugin names; each needs `<check>.type`, has a
 *   reaction `<check>.on_fault` (default `error`), plus the parameters of the plugin under
 *   `<check>.`. There is no global default: every check states its reaction.
 * - `on_policy_failure` (string, default `error`): reaction to a failed policy step (hold, damp,
 *   safe or error).
 * - `executors` (string array): executor names; each needs `<executor>.type` (plugin class).
 * - `kinematics.enabled`, `kinematics.joints` / `kinematics.excluded_joints`,
 *   `kinematics.use_mimic`: optional whole-body Kinematics model, fed from the
 *   `<joint>/position` and `<joint>/velocity` state entries (registered here). The host
 *   updates kinematics() with update_kinematics(). The policies' plugins get
 *   policy_kinematics() in PluginContext::kinematics, which always matches the state their step
 *   reads: the same model when the step runs in the host's thread, a second one updated by
 *   step() from its own state when it runs in another thread.
 * - `joint_position_offset.<joint>` (double per joint name, default 0): encoder reading minus true
 *   position of a joint whose encoder zero is wrong on this robot (see joint_position_offset()).
 *   Removed from the positions given to the kinematics, and read by the plugins that correct
 *   them (the mjlab stages, for every policy). The state entries keep the reading.
 *
 * A cycle: [controller: copy state interfaces] → read_sources() → update_kinematics() →
 * apply_safety_reset() → update_safety() → step() (unless a latched reaction is active) →
 * finish_step() (with the step's result) → node: write_executors() / controller: its
 * InterfaceExecutors.
 *
 * Every failing check is published latched on `~/safety_status`
 * (`policy_framework_msgs/msg/SafetyStatusArray`) when the set of failing checks or their
 * reactions change, e.g. for a user interface to show a fault as it happens.
 */
class PolicyRunner
{
public:
  /**
   * @brief Load and configure every plugin, create the `~/switch_policy`, `~/list_policies`
   *        and `~/reset_safety` (see apply_safety_reset()) services and the `~/active_policies`
   *        and `~/safety_status` publishers.
   * @param load_executors Load the `executors` as topic Executor plugins. The controller
   *        passes false and loads them itself as InterfaceExecutor plugins.
   * @param robot_description URDF of the robot; required only by the kinematics.
   * @param step_in_other_thread step() is called from another thread than update_kinematics(),
   *        on a copy of state() (e.g. the controller's inference thread).
   * @throws std::exception on any configuration error (missing parameter, plugin, model...).
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, bool load_executors = true,
    const std::string & robot_description = "", bool step_in_other_thread = false);

  /// @return State entries required by the policies that no input source provides.
  std::vector<std::string> unprovided_state() const;

  /**
   * @brief Start over with every policy cleared (at the next step()), and write the initial
   *        commands of the policy started, with every safety check reset and nothing latched.
   *        Hosts call it when they are activated, outside the control cycle: it reads the
   *        parameters.
   *
   * The policy started is, after a first restart() when `resume_last_policy` is true, the one
   * to resume (PolicyPipeline::resumable_index()); else `activation_policy`, or the default
   * (first) one when that is empty. An `activation_policy` that cannot start
   * (PolicyPipeline::startable()) is refused at configure() and when set. Drops a pending
   * `~/reset_safety` request, and accepts `~/switch_policy` requests until deactivate().
   *
   * Clears the faults, and the `~/safety_status` entries at the next update_safety().
   */
  void restart();

  /**
   * @brief Hosts call it when they are deactivated, or fail to activate after restart():
   *        `~/switch_policy` is refused until the next restart().
   */
  void deactivate() { pipeline_->hold(kHostInactive); }

  /**
   * @brief Apply a reset of the safety requested on `~/reset_safety` (std_srvs/Trigger), if
   *        any, so that the robot can go on without reactivating the host.
   *
   * Every check is reset (SafetyCheck::reset()) and neutral commands are lifted. A latched
   * HOLD, DAMP or SAFE (or, in policy_node, ERROR) is cleared and the policy restarts from the
   * default one with every policy cleared, since it was not stepped while latched; neutral
   * commands kept it running on its inputs, so it goes on. The service only records the
   * request: hosts call this on every cycle in their control thread, right before
   * update_safety(), which latches again at once whatever still fails and publishes the
   * `~/safety_status` entries left. Real-time safe while nothing was requested.
   * @return Whether the policy restarts: the host then resets what it resets when activated
   *         (e.g. the observation stamp, old by now, and a step still pending).
   */
  bool apply_safety_reset();

  /**
   * @brief Run the `safety.*` checks and every `safety_checks` plugin on state(), and apply the
   *        reaction of the most severe failing one. Hosts call it on every cycle, after
   *        refreshing state() and the kinematics and before step().
   *
   * Checks the active policy lists in `disabled_safety_checks` are skipped (not run), and reset
   * when they apply again, so that they start afresh; a latched reaction stays latched.
   * NEUTRAL_COMMANDS lasts while a failing check asks for it (kNeutralCommandsEntry); every
   * other reaction is latched until restart() or apply_safety_reset(), and only ever escalates.
   * Changes are logged and published on `~/safety_status`, every failing check with its own
   * reaction.
   * Real-time safe while every check passes; a failing check builds its reason.
   * @param observation_stamp Stamp of the observation of the last successful step (0: none).
   * @param now Current time in seconds, on the clock of the state stamps.
   * @return The reaction in effect: nothing when every check passes and nothing is latched.
   */
  std::optional<FaultReaction> update_safety(double observation_stamp, double now);

  /**
   * @brief Take the result of a step that just finished: a failed one is latched with
   *        `on_policy_failure`, listed as `policy_failure` on `~/safety_status` (a non-finite
   *        model output included); the inputs of a successful one are checked against their
   *        `max_age` (see TopicTerm), and the reaction of the most severe stale one is latched,
   *        listed as `policy_input` on `~/safety_status`. Hosts call it when they get the
   *        result, in their own thread (with an inference thread: when they collect it, before
   *        the next step starts).
   * @param status What step() returned.
   * @param now Current time in seconds, on the clock of the receive times.
   * @return The reaction the host applies before using the commands, if any.
   */
  std::optional<FaultReaction> finish_step(PolicyPipeline::Status status, double now);

  /// The input names of every policy (from its preprocessor's input_stamps()), by policy.
  struct PolicyInputs
  {
    std::string policy;
    std::vector<std::string> inputs;
  };
  /// @return The inputs of every policy, in the order they were configured.
  const std::vector<PolicyInputs> & policy_inputs() const { return policy_inputs_; }

  /// @return Every reaction the configuration can lead to, for hosts to check their support.
  std::vector<FaultReaction> fault_reactions() const;

  /// Copy the latest data of every input source into state(). @p now in seconds.
  void read_sources(double now);

  /**
   * @brief Update kinematics() (if any) from the joint positions and velocities of state(),
   *        once all of them were received. Real-time safe. Hosts call it after refreshing
   *        state(), at least once per policy step and before it (the controller: every update).
   */
  void update_kinematics();

  /**
   * @brief Run one step of the active policy, and publish `~/active_policies` when it changed.
   *        Never throws; exceptions are reported as ERROR.
   */
  PolicyPipeline::Status step() { return step(state_, commands_); }
  /**
   * @brief The same on other stores with the layout of state() and commands() (copies of
   *        them), e.g. owned by an inference thread. Call from one thread at a time.
   */
  PolicyPipeline::Status step(const DataStore & state, DataStore & commands);

  /// Send commands() through every executor.
  void write_executors();

  /// @return (name, plugin class) of each configured `executors` entry, loaded or not.
  const std::vector<std::pair<std::string, std::string>> & executor_types() const
  {
    return executor_types_;
  }

  /// @return The kinematics of the latest state(), null unless `kinematics.enabled`.
  const std::shared_ptr<Kinematics> & kinematics() const { return kinematics_.model; }
  /// @return The kinematics of the state of the current policy step, given to the plugins.
  const std::shared_ptr<Kinematics> & policy_kinematics() const { return policy_kinematics_.model; }

  /**
   * @brief Ask to switch to the policy @p name at the next step(), as `~/switch_policy` does
   *        (see PolicyPipeline::request_switch()). Thread-safe.
   * @param[out] message Human readable outcome.
   * @return false when the switch is refused (unknown policy, non-interruptible active policy,
   *         inactive host, latched stop, or a switch already pending).
   */
  bool request_switch(const std::string & name, std::string & message)
  {
    return pipeline_->request_switch(name, message);
  }

  DataStore & state() { return state_; }
  DataStore & commands() { return commands_; }
  /// @return The policies, read-only: the runner alone restarts or holds them, in step with
  ///         its safety (switch with request_switch()).
  const PolicyPipeline & pipeline() const { return *pipeline_; }

private:
  /**
   * @brief Latch a failed policy step (including a non-finite model output) with
   *        `on_policy_failure`, listed as `policy_failure` on `~/safety_status`.
   * @return The reaction in effect.
   */
  FaultReaction policy_failure(const std::string & reason);

  /**
   * @brief Make the user command plugins use their neutral command (@p on true) or accept the
   *        commands again (see CommandGate), e.g. while a fault with the NEUTRAL_COMMANDS
   *        reaction is active. Writes kNeutralCommandsEntry in state(); real-time safe.
   * @param now Stamp of the entry, in seconds.
   */
  void set_neutral_commands(bool on, double now) { state_.set(neutral_idx_, on ? 1.0 : 0.0, now); }

  /// The input-age check of finish_step() after a successful step.
  std::optional<FaultReaction> check_input_ages(double now);

  /// A kinematics model with the buffers to feed it from a store, one per feeding thread.
  struct KinematicsFeed
  {
    std::shared_ptr<Kinematics> model;
    Eigen::VectorXd q, v;
  };
  /// Create the kinematics and register their state entries when `kinematics.enabled`.
  void configure_kinematics(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & robot_description,
    bool step_in_other_thread);
  /// @throws std::runtime_error on a `joint_position_offset` that is not finite, or of a joint
  ///         whose position is neither read nor commanded (a typo).
  void check_joint_position_offsets(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node) const;
  /// Update @p feed from the joint positions and velocities of @p state, once all were received.
  void update_kinematics(KinematicsFeed & feed, const DataStore & state) const;

  // Not the node itself: PolicyNode owns its runner, a node pointer here would be a cycle.
  rclcpp::Logger logger_ = rclcpp::get_logger("policy_runner");
  // Loaders must outlive the plugin instances created from them (declared first, destroyed
  // last).
  std::unique_ptr<pluginlib::ClassLoader<InputSource>> source_loader_;
  std::unique_ptr<pluginlib::ClassLoader<Preprocessor>> preprocessor_loader_;
  std::unique_ptr<pluginlib::ClassLoader<Inference>> inference_loader_;
  std::unique_ptr<pluginlib::ClassLoader<Postprocessor>> postprocessor_loader_;
  std::unique_ptr<pluginlib::ClassLoader<Executor>> executor_loader_;
  std::unique_ptr<pluginlib::ClassLoader<SafetyCheck>> safety_check_loader_;

  KinematicsFeed kinematics_;         ///< Of state(), fed by update_kinematics().
  KinematicsFeed policy_kinematics_;  ///< Of the step's state; may share kinematics_'s model.
  // State indices of the kinematics joints, in joint_names() order.
  std::vector<size_t> kinematics_position_idx_;
  std::vector<size_t> kinematics_velocity_idx_;
  std::vector<double> kinematics_offset_;  ///< Removed from the positions, see configure().
  std::vector<std::shared_ptr<InputSource>> sources_;
  /// Topic subscriptions of the observation terms of every policy, latched by step().
  std::shared_ptr<TopicCache> topics_;
  std::vector<std::shared_ptr<Executor>> executors_;
  std::vector<std::pair<std::string, std::string>> executor_types_;
  // unique_ptr: the pipeline holds atomics, so it is replaced rather than reassigned.
  std::unique_ptr<PolicyPipeline> pipeline_ = std::make_unique<PolicyPipeline>();
  DataStore state_;
  DataStore commands_;
  rclcpp::Service<policy_framework_msgs::srv::SwitchPolicy>::SharedPtr switch_service_;
  rclcpp::Service<policy_framework_msgs::srv::ListPolicies>::SharedPtr list_service_;
  /// Response of `~/list_policies`, built at configure.
  std::vector<policy_framework_msgs::msg::PolicyInfo> policy_infos_;
  /// The parameters, kept for those restart() reads at every activation (they can change).
  std::shared_ptr<policy_runner::ParamListener> params_;
  bool activated_ = false;  ///< restart() ran since configure(): there is a policy to resume.
  /// Refuses an `activation_policy` that cannot start (PolicyPipeline::startable()).
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr activation_policy_check_;
  std::unique_ptr<realtime_tools::RealtimePublisher<policy_framework_msgs::msg::ActivePolicies>>
    active_pub_;
  policy_framework_msgs::msg::ActivePolicies active_msg_;
  /// active_msg_ is not published yet: try_publish() fails while the previous one is pending.
  bool active_pending_ = false;

  /// A loaded `safety_checks` plugin.
  struct Check
  {
    std::string name;
    std::shared_ptr<SafetyCheck> check;
    FaultReaction on_fault;
    std::vector<FaultReaction> declared;  ///< Its possible_reactions().
    bool skipped = false;  ///< Disabled by the policy active at the previous update_safety().
  };
  /// The checks a policy disables (`<policy>.disabled_safety_checks`).
  struct PolicySafety
  {
    SafetyMonitor::Checks monitor;
    std::vector<bool> checks;  ///< Per checks_ entry.
  };
  /// Load the monitor and the `safety_checks` plugins, after the policies.
  void configure_safety(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const policy_runner::Params & params,
    const std::string & robot_description);
  /// Escalate latched_ to @p reaction, never back.
  void escalate(FaultReaction reaction);
  /// Log a change of the reaction in effect, @p effective (each fault is logged by log_fault()).
  void report(std::optional<FaultReaction> effective);
  /// Log the fault of @p slot with its reason and reaction, once set_fault() reported it.
  void log_fault(size_t slot) const;
  /// Reset every check, lift neutral commands and forget the latched reaction.
  void clear_safety();
  /**
   * @brief Record that the fault slot @p slot fails with @p reaction (nothing: it passes).
   *
   * A slot failing with a stop (any reaction but LOG or NEUTRAL_COMMANDS) keeps it until
   * restart() or apply_safety_reset(), like latched_, so that the cause of a stop stays on
   * `~/safety_status`; it only escalates.
   * @param items The entries the reason names (e.g. the indices of the joints out of their
   *        limits), so that the reason is renewed when they change, not when only a value does.
   * @return true when the slot's reason must be (re)written and logged (log_fault()): it starts
   *         failing, its reaction changed, or, with the same reaction, its items changed. Not on
   *         every cycle, so that a reason with a changing value (an age) does not cause a
   *         message per cycle.
   */
  bool set_fault(
    size_t slot, std::optional<FaultReaction> reaction, const std::vector<size_t> & items = {});
  /// Publish `~/safety_status` when a slot or the reaction in effect changed since the last
  /// message, and retry a message not sent yet.
  void publish_status();

  SafetyMonitor monitor_;
  FaultReaction policy_failure_reaction_ = FaultReaction::ERROR;
  /// Reaction of each monitor check, indexed by SafetyMonitor::bit().
  std::array<FaultReaction, 3> monitor_on_fault_{};
  std::vector<FaultReaction> monitor_reactions_;  ///< Of the enabled monitor checks.
  std::vector<Check> checks_;
  std::vector<PolicySafety> policy_safety_;  ///< Per policy, in the pipeline order.
  /// A source with a `max_age`.
  struct SourceAge
  {
    std::string name;
    std::shared_ptr<InputSource> source;
    double max_age;
    FaultReaction on_fault;
  };
  std::vector<SourceAge> source_ages_;
  std::vector<FaultReaction> input_age_reactions_;  ///< Of the inputs with a max_age.
  std::vector<PolicyInputs> policy_inputs_;
  /// Why `~/switch_policy` is refused while the host is inactive (PolicyPipeline::hold()).
  static constexpr const char * kHostInactive = "the host is not active";
  std::optional<FaultReaction> latched_;  ///< Latched reaction, until restart() or a reset.
  /// Set by `~/reset_safety`, applied by apply_safety_reset() in the control thread.
  std::atomic<bool> reset_requested_{false};
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  std::optional<FaultReaction> reported_;  ///< Reaction in effect when last logged.
  std::string check_reason_;               ///< Written by a failing check.

  /// A possible cause of a fault, a `~/safety_status` entry while it fails.
  struct FaultSlot
  {
    std::string name;
    std::optional<FaultReaction> reaction;  ///< Failing with it; nothing: passing.
    std::string reason;                     ///< Of when the reaction or the items last changed.
    std::vector<size_t> items;              ///< Entries named by the reason, see set_fault().
  };
  // In the order of the message: the monitor checks (one per SafetyMonitor::Check), then
  // source_ages_, checks_, the stale input of the policy and the policy failure.
  std::vector<FaultSlot> fault_slots_;
  size_t source_slots_ = 0;  ///< First slot of source_ages_.
  size_t check_slots_ = 0;   ///< First slot of checks_.
  size_t input_slot_ = 0;
  size_t failure_slot_ = 0;
  /// Reactions of fault_slots_ and the reaction in effect in the last message built.
  std::vector<std::optional<FaultReaction>> published_slots_;
  bool reasons_changed_ = false;  ///< A reason was renewed since the last status message.
  std::vector<size_t> stale_;     ///< The stale inputs of the last check_input_ages().
  std::optional<FaultReaction> published_reaction_;
  rclcpp::Clock::SharedPtr clock_;
  std::unique_ptr<realtime_tools::RealtimePublisher<policy_framework_msgs::msg::SafetyStatusArray>>
    status_pub_;
  policy_framework_msgs::msg::SafetyStatusArray status_msg_;
  bool status_pending_ = false;  ///< status_msg_ is not published yet.

  // Used only from step(), to log transitions once instead of every cycle.
  CommandGate command_gate_;
  size_t neutral_idx_ = 0;  ///< kNeutralCommandsEntry in state_.
  bool commands_accepted_ = true;
  PolicyPipeline::Status last_status_ = PolicyPipeline::Status::OK;
  /// When the last "Waiting for input data" warning was logged, to repeat it while waiting.
  std::chrono::steady_clock::time_point last_waiting_log_;
  std::string last_policy_;
};

}  // namespace policy_framework

#endif  // POLICY_FRAMEWORK__HOSTS__POLICY_RUNNER_HPP_
