# ros2_policy_framework

Run learned policies (e.g. mjlab-trained ONNX policies) on ROS 2 robots, with a clear split
between **where data comes from**, **what the policy does with it** and **where commands go**.
The same policy configuration runs

- as a **standalone node**: topics in, topics out; or
- as a **ros2_control controller**: state interfaces and/or topics in, command interfaces out,
  in the control loop, with inference in its own thread (`async_inference`) or fully
  asynchronous (`is_async`),

and several policies can be loaded at once and **switched at runtime**.

This README is the reference (parameters, plugins, behaviour). The concepts, with diagrams of
how the data flows and how the pieces fit, are explained in [`docs/`](docs/index.rst); the
features are summarised in [`docs/features.rst`](docs/features.rst).

## Packages

| Package | Content |
|---------|---------|
| `policy_framework` | Core: plugin base classes (incl. `ObservationTerm`, `TopicTerm`, `CommandTerm`), `DataStore`, `PolicyPipeline`, `PolicyRunner`, `Kinematics`, `PolicyNode` (standalone), `PolicyController` (ros2_control), generic plugins (ONNX inference, topic sources, MultiDOFCommand executor, PD effort and reference interface executors, concat/split stages, `StateBoundsCheck`, `JumpCheck`, `EncoderMismatchCheck`, `StateValueCheck` and `MockSafetyCheck` safety checks), `SafetyCheck` plugin interface, `SafetyMonitor` (built-in state checks)|
| `policy_framework_msgs` | Interfaces: the `SwitchPolicy` and `ListPolicies` services, the `ActivePolicies`, `PolicyInfo`, `SafetyStatus` and `SafetyStatusArray` messages and the `MockFault` message |
| `policy_framework_mjlab` | Pre/postprocessor plugins for mjlab and pal_mjlab policies (observation terms with history, action scaling, per-policy gains), the `TwistCommandTerm`, `ScalarTerm`, `PositionCommandTerm`, `QuaternionCommandTerm` and `PoseCommandTerm` observation terms and the Kangaroo deployment config/launch |

### Repository layout

`policy_framework` groups its files by role, with the same folders under `include/policy_framework/`,
`src/`, `test/` and `params/` (parameter definitions), where they apply (`interfaces/` is header-only):

| Folder | Content | Example include |
|--------|---------|-----------------|
| `interfaces/` | Plugin base classes, one header per kind (`Inference`, `Preprocessor`, `Postprocessor`, `InputSource`, `Executor`, `InterfaceExecutor`, `SafetyCheck`, observation terms) and their shared types (`types.hpp`, `plugin_context.hpp`) | `policy_framework/interfaces/preprocessor.hpp` |
| `core/` | What the hosts are built on: `DataStore`, `PolicyPipeline`, `Kinematics`, `SafetyMonitor`, `LatestMessage` | `policy_framework/core/data_store.hpp` |
| `hosts/` | `PolicyRunner`, `PolicyNode` (standalone), `PolicyController` (ros2_control) | `policy_framework/hosts/policy_controller.hpp` |
| `plugins/<kind>/` | The generic plugins: `sources/`, `inference/`, `stages/`, `executors/`, `safety/` | `policy_framework/plugins/executors/interface_executors.hpp` |

The generic plugins are loaded by name through pluginlib, so their headers are internal
(`src/plugins/<kind>/`) and not installed. The exception is a plugin that other packages build
on: `interface_executors.hpp` (`PdEffortExecutor`, which other executors wrap) stays in
`include/policy_framework/plugins/`. The same rule holds for `policy_framework_mjlab`, whose
metadata parsing helpers (`src/metadata.hpp`) are internal.

`policy_framework/plugin_interfaces.hpp` includes every interface except the observation terms.
Test models and URDF are in `policy_framework/test/fixtures/`.

`policy_framework_mjlab` is small and stays flat. It has its test-only term plugins in
`test/plugins/`, one configuration folder per robot (`config/kangaroo/`) and its command line
tool in `scripts/`.

## Architecture

```
                 shared by all policies                 one per policy                 shared
 ┌──────────────────────────────────┐   ┌────────────────────────────────────────┐   ┌─────────────────────────┐
 │ InputSource plugins (topics)  ─┐ │   │ Preprocessor → Inference → Postprocessor│   │ node: Executor plugins  │
 │ state interfaces (controller) ─┴─┼──▶│   state ──▶ TensorMap ──▶ TensorMap ──▶  ├──▶│  (topics)               │
 │            state DataStore       │   │                             commands   │   │ controller: Interface-  │
 │                │                 │   │                                        │   │  Executor plugins       │
 └────────────────┼─────────────────┘   └────────────────────────────────────────┘   └─────────────────────────┘
                  ▼
   safety: SafetyMonitor + SafetyCheck plugins ──▶ fault reaction (neutral commands via a state entry, hold, damp, safe, error)
```

- **DataStore**: flat table of named scalars, named like ros2_control interfaces
  (`leg_left_1_joint/position`, `torso_imu_sensor/orientation.x`, `cmd_vel/linear.x`). Topic
  sources write the names the equivalent state interfaces have, so moving an input between a
  topic and a state interface is configuration only. Entries are registered while configuring;
  the control cycle only uses indices.
- **Preprocessor**: state store → model inputs. It also gets the previous step's outputs
  (last action, autoregressive motion reference) and owns the observation history.
  `MjlabPreprocessor` takes **`ObservationTerm` plugins**, fed by the state store or directly
  by a topic.
- **Inference**: runs the model on named float32 tensors (`TensorMap`), so the other stages do
  not depend on the backend (`OnnxInference`: ONNX Runtime, CPU).
- **Postprocessor**: model outputs → named commands (`<joint>/position`, ...).
- **Executors**: send the commands. Node: `Executor` plugins publishing topics. Controller:
  `InterfaceExecutor` plugins computing command interface values, e.g. a PD law into efforts
  (`PdEffortExecutor`) or references of a chained controller (`ReferenceInterfaceExecutor`).

One cycle: [controller: state interfaces] → sources → kinematics → safety checks →
preprocessor → inference → postprocessor → term input ages (`max_age`) → executors. While an
input was never received the preprocessor skips the step: the node sends nothing, the
controller's executors hold the robot (`write_initial()`) until the first commands, then keep
the last commands (see Safety). A failing safety check applies its reaction
(see `docs/safety.rst`); `log` only flags it, and while a stop (`hold`, `damp`, `safe`,
`error`) is latched the policy is not stepped. A stale term input latches its reaction too, and that step's commands are not
applied.

## Running

### Standalone node

```bash
ros2 run policy_framework policy_node --ros-args --params-file my_policies.yaml
```

A lifecycle node that configures and activates itself (`autostart`). Every policy input must
come from an input source (configuration fails listing the missing ones); commands leave
through topic executors. The policy steps on a timer at `update_rate`, which follows `/clock`
with `use_sim_time`. Crashes print a stack trace (`backward_ros`). The safety checks run on
every tick: a fault with a latched reaction, or a failed policy step, stops the commands until
the node is reactivated or its safety is reset (see [Safety reset](#safety-reset); the node
does not own the hardware); neutral commands keep the policy running.

### ros2_control controller

```yaml
controller_manager:
  ros__parameters:
    policy_controller:
      type: policy_framework/PolicyController

policy_controller:
  ros__parameters:
    update_rate: 1000        # executors (PD law) run on every update
    policy_rate: 50.0        # see Rates
    async_inference: true    # see Async inference
    sources: []              # anything not provided by a source is claimed as state interface
    executors: [pd]
    pd:
      type: policy_framework/PdEffortExecutor   # effort = kp (q_ref - q) + kd (dq_ref - dq)
    # ... policies as below
```

or, chaining into a pid_controller that closes the loop:

```yaml
    update_rate: 50
    executors: [reference]
    reference:
      type: policy_framework/ReferenceInterfaceExecutor
      prefix: rl_impedance_controller   # writes rl_impedance_controller/<joint>/position|velocity
```

- **Inputs**: every state entry no input source provides is claimed as the state interface of
  the same name, so topics, state interfaces or a mix all work. Feedback an executor needs on
  every update (e.g. PD joint positions/velocities) must come from state interfaces.
- **Outputs**: each executor claims its command interfaces (`PdEffortExecutor`:
  `<joint>/effort`; `ReferenceInterfaceExecutor`: `<prefix>/<entry>`); two executors cannot
  claim the same one. Topic executors are rejected (node only).
- **Rates**: the policy steps every `update_rate / policy_rate` updates (an integer; 0: every
  update), and topic sources are read on those steps. Executors and the kinematics run on every
  update, e.g. a 1 kHz PD law with a 50 Hz policy.
- **Async inference** (`async_inference: true`, recommended with a PD law): only the policy
  step runs in its own real-time thread (`SCHED_FIFO`
  `inference_async_parameters.thread_priority`, below the controller manager's 50; pinned to
  `inference_async_parameters.cpu_affinity` when set, e.g. the fast cores that the hardware
  and the controller manager leave free). Each policy tick hands over a copy of the state and
  triggers the step without waiting; its commands apply from the first update after it
  finished, and a tick that finds the step still running, or the thread busy for an instant,
  is skipped with a warning. Without real-time permissions the thread uses the default
  scheduler.
- **is_async**: the standard ros2_control option moves the whole `update()` to its own thread.
  Suits a reference executor, not a PD law. Exclusive with `async_inference`.
- **Safety**:
  - *Hold*: from activation until the active policy produced its first commands (it may wait
    for an input, or for its first inference) the executors hold the robot where it is:
    `PdEffortExecutor` runs its PD law around the joint positions at activation, with the gains
    the policy provides before its first step (`gains_as_commands`) or its `stiffness`/`damping`
    parameters; `ReferenceInterfaceExecutor` writes nothing (the chained controller holds).
    After that, a step waiting for data keeps the last commands.
  - *Safe values*: on deactivation each executor writes its safe values: zero effort for
    `PdEffortExecutor`, nothing for `ReferenceInterfaceExecutor`.
  - *Fault reactions*: the safety checks run on every update, before the policy. A failing
    check applies its reaction; a failed policy step (including a non-finite model output,
    which never reaches the commands) applies `on_policy_failure`; the logged and published
    reason says which policy failed and why (e.g. `model output 'actions' is not finite`).
    `log` changes nothing. While a reaction other than `log` or
    `neutral_commands` is latched the policy is neither stepped nor followed: the executors
    write `hold`, `damp` or `safe` on every update until the controller is reactivated or its
    safety is reset (see [Safety reset](#safety-reset)), or for `error` they write their safe
    values and `update()` returns `ERROR` (the controller manager deactivates the controller
    and activates its `fallback_controllers`). A reaction an executor cannot apply is refused
    while configuring. Every failing check is published on `~/safety_status` (see
    [Safety status](#safety-status)). See `docs/safety.rst`.
  - *Unreadable state interfaces* (locked by their writer, e.g. an asynchronous hardware
    component): the previous value is used for up to `max_failed_reads` consecutive updates;
    one more writes the safe values and returns `ERROR`.
  - *Refused activation*: the hardware is read before controllers activate, so a state
    interface that still reads NaN has a driver that does not write it (e.g. a missing
    sensor). Activation fails while one does (the log names them), or while a safety check
    whose reaction stops the policy already fails (not `log` or `neutral_commands`); the
    controller stays inactive. A failed activation also stops the switch of the command
    interfaces (e.g. to effort mode), whereas a `damp` or `safe` reaction in effort mode lets
    the robot fall. After activation a NaN goes through and fails the step
    (`on_policy_failure`). The input sources are read before the checks, so a check on a
    topic entry sees its latest message; the policy still waits for a source's first message. `check_on_activation: false` turns this off: the controller activates, waits for
    a state interface that reads NaN, and applies a failing check's reaction in the first
    update.
  - *Waiting for input data*: while the active policy waits, a warning names the inputs it
    is missing (for `MjlabPreprocessor`, the observation terms and extra model inputs that
    are not ready), on the first waiting step and again every 5 s until it runs, e.g.
    `Waiting for input data of policy 'loco': missing [command]`. A
    preprocessor that does not report them (`Preprocessor::missing_inputs()`) logs
    `unknown inputs`.
  - *Safety entry* (`safety_entry`, e.g. `rl_safety_controller/safe`): a state entry, claimed
    as a state interface, that is 0 while user commands must be ignored. The policy keeps
    running (the robot keeps balancing) with neutral commands: zero velocity (`TwistSource`,
    `TwistCommandTerm`). Transitions are logged. The same
    neutral commands are used while the runner sets the `policy_framework/neutral_commands`
    state entry (the `NEUTRAL_COMMANDS` fault reaction; see `docs/safety.rst`).
- **Introspection**: the controller publishes its own pal_statistics topic,
  `/<controller>/introspection_data/{names,values,full}` (not the controller manager's
  shared `introspection_data`), on every update:
  - `step_time_us`: total duration of the last policy step;
  - `preprocessor_time_us`, `inference_time_us`, `postprocessor_time_us`: its stages
    (0 for a stage that did not run, e.g. while waiting for data). Their sum is at most
    `step_time_us`, which also covers switching and the inactive policies' `observe()`;
  - `observation_age_ms`: age of the oldest input of that step when its commands were
    applied;
  - `input_age_ms.<policy>.<input>`: age of each input (a term, or an entry for
    `ConcatPreprocessor`; 0 for the inputs of an inactive policy);
  - `update_time_us`: duration of the whole last update (with `async_inference`, only the
    hand-over to the inference thread, not the step);
  - `state_read_time_us`, `read_sources_time_us`, `kinematics_time_us`, `safety_time_us`,
    `executors_time_us`: its items: reading the state interfaces, reading the input sources
    (policy ticks only), updating the kinematics, the safety checks, and the executors
    writing the command interfaces (including a fault reaction). 0 for an item that did not
    run, e.g. after a fault.

  Also available as `PolicyController::timing()`, `PolicyController::update_timing()` and
  `PolicyController::input_age_ms()`.
  For example: `ros2 topic echo /policy_controller/introspection_data/full`, or plot them
  with PlotJuggler (see the Introspection section of `docs/data_flow.rst`).

  > Changed: these values used to be on ros2_control's introspection as
  > `<controller>.<name>`, with `policy_step_time_us` now named `step_time_us`.

## Configuration

### Parameters

All parameters are declared and validated with
[generate_parameter_library](https://github.com/PickNikRobotics/generate_parameter_library)
(definitions in the `params/` YAML files of each package), read at configure time and read-only, except
the observation term parameters (`<policy>.terms.<term>.type`, `.max_age`, `.max_age_on_fault`,
`.timeout`, ...), which are declared when the term is configured and checked by its code; a
`terms.<term>.*` or `extra_inputs.<input>.*` parameter naming no term or input of the model is
refused. Invalid
values fail configuration with the parameter name. Write floating point values with a decimal point (`50.0`).
The [Parameters page](docs/parameters.rst) of the docs is generated from these YAML files and lists
every declared parameter with its type, default and constraints, each plugin's defaults as a
parameter file, and the mjlab `terms.*` and `extra_inputs.*` parameters declared in code.

| Parameter | Description |
|-----------|-------------|
| `sources` | Input source names; each needs `<source>.type`, may have `<source>.max_age` (s, default 0: off; a fault when its latest message arrived longer ago, on the receive time) with the reaction `<source>.max_age_on_fault` (default `error`); not for a command source, whose timeout handles a stopped operator. Covers input sources only: state interfaces are fresh by construction, and an observation term with its own subscription has its own `max_age` (see [Writing plugins](#writing-plugins)) |
| `policies` | Policy names (required); the first one is the default |
| `activation_policy` | Policy started at each activation of the node/controller (default empty: the first one); not a `max_steps` or non-interruptible policy. Changeable at runtime, see [Policy switching](#policy-switching) |
| `resume_last_policy` | On a reactivation, start the policy active at the deactivation (for a `max_steps` motion, the one it returns to) instead of `activation_policy` (default `false`). Changeable at runtime |
| `<policy>.preprocessor` / `.postprocessor` | Plugin classes (required) |
| `<policy>.inference` | Plugin class, default `policy_framework/OnnxInference` |
| `<policy>.max_steps`, `.interruptible` | Switching, see below |
| `<policy>.disabled_safety_checks` | Safety checks skipped while this policy is active (default none), e.g. a joint velocity bound for a jump: names from `safety_checks`, or the monitor checks `tilt`, `joint_position_limits`, `max_input_age`; an unknown name is refused. A disabled check is reset when it applies again; a latched fault stays latched across switches; a source's or term's `max_age` always applies. See [Checks per policy](docs/safety.rst) |
| `<policy>.<plugin param>` | Parameters of the policy's plugins |
| `<policy>.terms.<term>.max_age`, `.max_age_on_fault` | A `TopicTerm`: fault when its latest message arrived longer ago than this, in s, on the receive time (default 0: off), checked after each step of its policy; reaction `hold`, `damp`, `safe` or `error` (default `error`). Refused by a `CommandTerm` (it has its `timeout`). See [Writing plugins](#writing-plugins) |
| `executors` | Executor names; each needs `<executor>.type` (`Executor` in the node, `InterfaceExecutor` in the controller) |
| `kinematics.enabled`, `kinematics.joints`, `kinematics.excluded_joints`, `kinematics.use_mimic` | Whole-body kinematics (default false), see below |
| `safety_entry` | State entry that is 0 while user commands must be ignored (default empty: always accepted), see Safety |
| `safety.max_tilt`, `safety.imu` | Fault when the IMU z axis tilts more than this from the vertical, in rad, or the orientation is not finite (default 0: off) |
| `safety.joint_position_limits`, `safety.position_margin` | Fault when a commanded joint leaves its robot description limits narrowed by the margin, or its position is not finite (default false, 0); refused when it covers no joint (no `<joint>/position` command of a joint with limits) |
| `safety.max_input_age` | Fault when the observation of the last step is older than this, in s (default 0: off) |
| `safety.tilt_on_fault`, `.joint_position_on_fault`, `.input_age_on_fault` | Reaction to each of these checks (default `error`): `log` (tilt and joint position limits only), `neutral_commands`, `hold`, `damp`, `safe`, `error`, see `docs/safety.rst` |
| `safety_checks` | `SafetyCheck` plugin names; each needs `<check>.type` and has a reaction `<check>.on_fault` (default `error`; `log` to only flag it, see [Safety status](#safety-status)). There is no global default reaction: every check states its own |
| `on_policy_failure` | Reaction to a failed policy step, including a non-finite model output (default `error`): `hold`, `damp`, `safe` or `error` (not `neutral_commands`: the policy itself failed) |
| `policy_rate` | Controller: policy rate in Hz (default 0 = every update) |
| `check_on_activation` | Controller: refuse activation while a state interface reads NaN or a safety check that stops the policy already fails (default `true`); `false` activates, waits for a NaN state interface and reacts to a failing check in the first update. See [Refused activation](docs/safety.rst) |
| `state_interface_remap` | Controller: ROS-style `<entry>:=<interface>` remaps that read a state entry from another state interface instead of the one of the same name, e.g. `state_interface_remap: ["leg_left_1_joint/position:=leg_left_1_joint/absolute_position"]`: the observations, the executors (PD feedback), the safety position limits and the kinematics of that joint all use the absolute encoder. Only the listed entries are remapped. Rejected for an entry nothing reads from a state interface (likely a typo). For an `EncoderMismatchCheck` on a remapped joint, also remap `<joint>/incremental_position:=<joint>/position`, set the check's `position_interface: incremental_position` and list `<joint>/absolute_position` in `allowed_shared_state_interfaces`. Remaps do not chain (each entry reads the interface on its right-hand side, as in ROS) |
| `allowed_shared_state_interfaces` | Controller: state interfaces accepted, with a warning naming the entries, although they feed several entries through `state_interface_remap` (default empty: any shared interface fails configuring). Per interface, so an accidental share elsewhere still fails; a listed interface that is not shared fails too. **For a listed interface, the configuration is the user's responsibility**: the controller cannot tell whether a safety check compares a value with itself. See [Shared state interfaces](docs/safety.rst) |
| `max_failed_reads` | Controller: consecutive updates with an unreadable state interface that are tolerated (default 5) |
| `async_inference`, `inference_async_parameters.thread_priority`, `inference_async_parameters.cpu_affinity` | Controller: policy step in its own thread (default false), its priority (default 40) and CPUs (default any) |
| `update_rate` | Node: policy rate in Hz (default 50) |
| `autostart` | Node: configure and activate on startup (default true) |
| `robot_description` | Node: URDF for the kinematics and `safety.joint_position_limits` (the controller uses the controller manager's) |

### Policy switching

```bash
ros2 service call /<node or controller>/switch_policy policy_framework_msgs/srv/SwitchPolicy "{policy_name: jump}"
```

A switch applies at the start of the next step and calls `activate()` on the activated policy's
stages; requesting the active policy succeeds and changes nothing. A switch is refused while
the node/controller is inactive or a safety stop is latched (call `~/reset_safety` first):
the policy does not step then, and the next activation or reset starts over (a reset from the
first policy, an activation as below). A policy keeps its memory (history, previous
outputs) when switched away and back, as `pal_policy_deployer` does, and while it is not active
its preprocessor still `observe()`s every step, so its observation history follows the robot
and it resumes from the real recent past. The memory is cleared only before its first
activation and on every (re)activation of the node/controller, which also restarts the first
policy (or the one chosen below); a [safety reset](#safety-reset) after a latched `hold`, `damp` or `safe` (or `error` in the node) does the
same. Per policy, `max_steps` (default 0 = unlimited) returns to the policy that was
running before it after N steps (e.g. a jump motion; the first policy after a restart), unless a switch accepted meanwhile is still pending (refused on the first policy, which has nothing to return to), and `interruptible: false` rejects switches while it runs (refused on the first policy, which no switch could then leave).
Each activation starts the first policy unless `activation_policy` names another, or
`resume_last_policy: true` resumes the one active at the deactivation (on a reactivation;
for a `max_steps` motion, the one it returns to). Both are read at each activation and can
change at runtime:

```bash
ros2 param set /<node or controller> activation_policy run
ros2 param set /<node or controller> resume_last_policy true
```

A request while another switch (or that return) is pending is refused until it applies, one
policy period later, so an accepted switch always runs.
All models are loaded at configuration: switching never loads a model; the only work on a
switch is a log line and the `~/active_policies` message.

The loaded policies (name, stage plugins, `max_steps`, `interruptible`; the first one is the
default) are listed by the `~/list_policies` service. The `~/active_policies` topic holds the
policies being run, as an array for when several can run at once (today exactly one). It is
latched (transient local, depth 1) and published when the active policy changes, first at the
first step after the host is configured; it keeps its last value while no step runs (host
inactive, latched fault). Subscribe with a transient local QoS to get the current value:

```bash
ros2 service call /<node or controller>/list_policies policy_framework_msgs/srv/ListPolicies
ros2 topic echo --qos-durability transient_local /<node or controller>/active_policies
```

### Safety reset

```bash
ros2 service call /<node or controller>/reset_safety std_srvs/srv/Trigger
```

Clears what the safety latched, so that the robot goes on without reactivating the host, e.g.
after a `damp`, or after a `persist` check kept `neutral_commands` on. Applied at the start of
the next cycle, before the checks run: every check is reset and runs again at once, so whatever
still fails latches again before the policy runs. After a latched `hold`, `damp` or `safe` the
first policy restarts from scratch (it was not stepped meanwhile) and the executors hold the
robot until its first step; after neutral commands only, the running policy simply goes on. An
`error` in the controller is not reset this way: the controller manager already deactivated it
and activated the `fallback_controllers`, and reactivation is the way back. See
`docs/safety.rst`.

### Safety status

The `~/safety_status` topic (`policy_framework_msgs/msg/SafetyStatusArray`) lists every failing
safety check, for a user interface to show a fault as it happens rather than reading the log.
Every check runs on every cycle, also after a failing one and while a reaction is latched, so
every failing one is listed with its own reaction, while the reaction in effect, the one acted
on, is the most severe. Each fault is also logged once when it appears, with its reason and its
own reaction, followed by the reaction in effect when it changes.
Each entry (`SafetyStatus`) has the `name` of what failed (a `safety_checks` name, a source
name, `tilt`, `joint_position_limits`, `max_input_age`, `policy_input` for the stale inputs of
the policy, `policy_failure`), its `reaction` and the logged `reason`. The reason of
`joint_position_limits` names every joint out of its limits, the one of `policy_input` every
stale input with its age (the reaction is the most severe of theirs); the array adds the
`reaction` in effect (the most severe, empty when every check passes), the `active_policy` and
a `stamp`.

It is latched (transient local, depth 1) and published when it changes: a check starts or stops
failing, its reaction changes, or the joints or inputs its reason names change while it fails
(the reason is renewed and logged again); not when only a value in a reason changes. The first
message, at configuration, is empty. A `log` or `neutral_commands` entry leaves when its check
passes again; an entry with any other reaction stays until the host is reactivated or its
safety is reset, so that the cause of the stop stays visible. An empty `statuses` means every
check passes.

```bash
ros2 topic echo --qos-durability transient_local /<node or controller>/safety_status
```

A check with `on_fault: log` (a `safety_checks` plugin, `safety.tilt_on_fault` or
`safety.joint_position_on_fault`) does nothing when it fails: it is listed here with the
reaction `log` and a warning is logged when the reaction in effect becomes `log`, nothing is
latched and the policy keeps running with the user's commands. Use it to try a new check or
tune its limits on the robot before giving it a reaction that acts; every check left on `log`
is named in a warning at configuration. Any other failing check wins over it. It is refused
where the policy would act on bad data: `on_policy_failure`, `<source>.max_age_on_fault`,
`safety.input_age_on_fault` and a term's `max_age_on_fault`.

```yaml
safety_checks: [warm]
warm:                         # only flags a temperature above 70 while trying the limit
  type: policy_framework/StateBoundsCheck
  prefixes: [leg_left_1_joint]
  interfaces: [temperature]
  temperature: {max: 70.0}
  on_fault: log
```

### Kinematics

```yaml
kinematics:
  enabled: true
  joints: []           # joints fed from the state; empty: every movable joint, others locked at zero
  excluded_joints: []  # or: joints locked at zero, every other movable joint fed from the state
  use_mimic: false     # true: URDF mimic joints follow their joint and need no state
```

Set `joints` or `excluded_joints`, not both. A locked joint is held at zero, so the links past it
are computed as if it were at zero. Joints that are not revolute, continuous or prismatic must
be left out through one of them.

With `use_mimic: true`, a URDF mimic joint is placed at `multiplier * joint + offset` from the
joint it mimics: it is not in `joint_names()` and has no state entry, it is locked with its joint
(at its offset), and listing it in `joints` is refused (list its joint), as is a mimic of a mimic
joint. With the default `false`,
a mimic joint is an ordinary joint that needs its own position and velocity.

A [Pinocchio](https://github.com/stack-of-tasks/pinocchio) model of the whole robot (fixed base
at the URDF root link), shared by all policies through `PluginContext::kinematics` and updated
from `<joint>/position` and `<joint>/velocity` (registered as state entries, so the controller
claims them) on every controller update or node tick, before the policy step, once all were
received. Its readers are thread-safe; see [Using the kinematics](#using-the-kinematics).
With `async_inference` the policies get a second model, computed in the inference thread from
the state snapshot of their step, so the frames a term reads always belong to the joint state
it reads; `PolicyController::kinematics()` keeps following the state interfaces on every update.
Limits: no base position or linear velocity in the world (needs a state estimator); joints
must be revolute, continuous or prismatic (lock the others).

### Joints the robot does not have

A policy trained on a robot with more joints can run on one without them when those joints can
be held fixed, e.g. a Kangaroo policy trained with the pelvis (`pelvis_1_joint`,
`pelvis_2_joint`) on a Kangaroo without one, with the pelvis at zero:

```yaml
sources: [cmd_vel, fixed_pelvis]
fixed_pelvis:
  type: policy_framework/ConstantSource
  entries: [pelvis_1_joint/position, pelvis_1_joint/velocity,
            pelvis_2_joint/position, pelvis_2_joint/velocity]
  values: [0.0, 0.0, 0.0, 0.0]
loco:
  postprocessor: policy_framework_mjlab/MjlabPostprocessor
  uncommanded_joints: [pelvis_1_joint, pelvis_2_joint]
```

- `ConstantSource` writes the fixed state the policy observes; as for any input source, the
  controller does not claim its entries as state interfaces.
- `uncommanded_joints` keeps the policy's actions for these joints but writes no commands (and
  no gains) for them, so no executor claims or sends anything for them.

`PdEffortExecutor` refuses a joint whose state an input source provides (its PD law needs the
real feedback), so a joint left out of `uncommanded_joints` fails the configuration instead of
being driven blind.

### Built-in plugins

| Plugin | Type | Parameters (under `<name>.`) |
|--------|------|------------------------------|
| `policy_framework/OnnxInference` | Inference | `model_path` (file, or directory: its first `.onnx` by name), `session_options.num_threads` (1: the calling thread alone; more: plus threads of ONNX Runtime), `session_options.config_entries` (empty; ONNX Runtime [session config entries](https://github.com/microsoft/onnxruntime/blob/main/include/onnxruntime/core/session/onnxruntime_session_options_config_keys.h) as `key=value`), `warm_start` (false: run once on zeroed inputs at configure so the first step has no initialisation peak); float32 tensors, dynamic dimensions fixed to 1 |
| `policy_framework/JointStateSource` | InputSource | `topic`, `joints` (empty = any) → `<joint>/position\|velocity\|effort` |
| `policy_framework/ImuSource` | InputSource | `topic`, `sensor_name` (source name) → `<sensor>/orientation.*`, `angular_velocity.*`, `linear_acceleration.*` |
| `policy_framework/TwistSource` | InputSource | `topic`, `timeout` (1.0 s, above zero; on the receive time) → `<name>/linear.*`, `angular.*`, stamped now; zero when absent, stale, not finite or gated (`safety_entry`, `neutral_commands`) |
| `policy_framework/OdometrySource` | InputSource | `topic` → `<name>/position.*`, `orientation.*`, `linear.*`, `angular.*` |
| `policy_framework/ConstantSource` | InputSource | `entries` (required), `values` (one per entry) → the entries, stamped now on every cycle; e.g. a joint the policy has but the robot does not (see [Joints the robot does not have](#joints-the-robot-does-not-have)) |
| `policy_framework/MultiDofCommandExecutor` | Executor (node) | `topic`, `values_interface` (`position`), `values_dot_interface` (`velocity`, empty: 0); drops a message while the previous one is being published |
| `policy_framework/PdEffortExecutor` | InterfaceExecutor | `joints` (default: every `<joint>/position` command; none is refused), `effort_interface` (`effort`), `stiffness`/`damping` (per joint, used when the policy writes no `<joint>/stiffness`/`damping` commands), `effort_limits.<joint>` (|effort| bound, one value per joint name, default 0: none, no `joints` list needed, e.g. `effort_limits.leg_left_1_joint: 150.0`; a name that is not a driven joint or a negative value is refused), `fault_damping.<joint>` (one value per joint name, default 0, no `joints` list needed, e.g. `fault_damping.leg_left_1_joint: 3.0`; a name that is not a driven joint or a negative value is refused; the `DAMP` fault reaction writes `-fault_damping · velocity` within the effort limits, supported only when every joint has a value above zero). Fault reactions: `HOLD` PD around the position at the fault, `DAMP`, `SAFE` zero effort; in `HOLD` and `DAMP` a joint with a missing value gets zero effort. Outside faults a joint with a missing or non-finite value is left unchanged |
| `policy_framework/StateBoundsCheck` | SafetyCheck | `prefixes`, `interfaces` → `<prefix>/<interface>`, `<interface>.min`/`.max` (at least one), `<interface>.hysteresis` (0: once failed, passes again only within the bounds narrowed by it), `trigger_cycles` (1), `escalation.count` (0: never) / `escalation.on_fault` (`error`): from that many entries failing at once, asks for that reaction instead of its `on_fault`; a non-finite value is out of bounds, an entry never received is not checked |
| `policy_framework/JumpCheck` | SafetyCheck | `prefixes`, `interfaces` → `<prefix>/<interface>`, `<interface>.max_delta` (required): fails on a change above it between two cycles (e.g. an encoder glitch) or a non-finite value; do not use on wrapping values |
| `policy_framework/EncoderMismatchCheck` | SafetyCheck | `joints` → `<joint>/absolute_position` and `<joint>/<position_interface>` (`position_interface`: default `position`, `incremental_position` on a joint remapped to the absolute encoder, see `state_interface_remap`), `tolerance` (required, above zero), `persist` (false): fails while both differ more than `tolerance` or one is not finite; with `persist`, keeps failing until reactivation or a [safety reset](#safety-reset) (only matters for `on_fault: neutral_commands`, the one reaction that recovers by itself; refused with `on_fault: log`, where it would report a fault long after its cause is gone); a joint is checked once both were received |
| `policy_framework/StateValueCheck` | SafetyCheck | `prefixes`, `interfaces` → `<prefix>/<interface>`, `<interface>.fault_values` (int array, required), `persist` (false): fails while an entry, rounded, is one of its `fault_values` (e.g. `mode: {fault_values: [103]}` for an actuator in error, `is_safe: {fault_values: [0]}`) or is not finite; the reason names every failing entry; `persist` as for `EncoderMismatchCheck` |
| `policy_framework/MockSafetyCheck` | SafetyCheck | `topic` (`~/<name>`, `policy_framework_msgs/msg/MockFault`), `reactions` (default empty): fails while the latest message has `fault: true`, with its `reaction` (empty: `on_fault`; must be listed in `reactions`, else `error`) and for its `duration` (s, 0: until the next message); reactivation forgets the latest message. For testing how the robot reacts to a fault only, see [safety](docs/safety.rst) |
| `policy_framework/ReferenceInterfaceExecutor` | InterfaceExecutor | `prefix` (empty: the entry name), `interfaces` (`[position, velocity]`) → `<prefix>/<joint>/<interface>`; entries never written are left unchanged; refused when no command entry has one of the `interfaces` |
| `policy_framework/ConcatPreprocessor` | Preprocessor | `input_tensor` (`obs`), `input_entries`: entries copied as-is |
| `policy_framework/SplitPostprocessor` | Postprocessor | `output_tensor` (`actions`), `output_entries`: values written as-is |
| `policy_framework_mjlab/MjlabPreprocessor` | Preprocessor | `imu_name` (`imu`), `imu_frame` (URDF link of the IMU, for the base terms of pal_mjlab exports), `velocity_command_name` (`cmd_vel`), `odometry_name` (`odom`), `observation_input` (`obs`), `unknown_extra_inputs` (`error`; `ignore`: an input with no filler stays at zero), `terms.<term>.type` |
| `policy_framework_mjlab/MjlabPostprocessor` | Postprocessor | `excluded_joints`, `uncommanded_joints` (non-excluded joints given no commands and no gains, with or without an action, see [MjlabPostprocessor](#mjlabpostprocessor)), `position_interface` (`position`), `velocity_interface` (`velocity`, empty: none), `gains_controller` (empty: none), `gains_as_commands` (false) |
| `policy_framework_mjlab/TwistCommandTerm` | ObservationTerm (a `CommandTerm`) | `topic` (`cmd_vel`), `timeout` (1.0 s, above zero; on the receive time), `components` (Twist components in order, default `[linear.x, linear.y, angular.z]`), `range.<component>` (`[min, max]` the component is clamped to; default none; one for a component not in `components` is refused) → the components, stamped with its receive time; zero (stamped now) when absent, stale, gated or a written component is not finite; a user command |
| `policy_framework_mjlab/ScalarTerm` | ObservationTerm | `value` (NaN: unset; `ros2 param set` applies it on the next cycle), `topic` (empty: none; `std_msgs/Float64`) → one value, the latest of the parameter and the topic, stamped now; not ready (the policy does not step, the term is reported missing) until a finite value is set, after which a non-finite value is refused (parameter) or ignored (message); no timeout. E.g. a `payload_mass` term (`terms.payload_mass.type: policy_framework_mjlab/ScalarTerm`) |
| `policy_framework_mjlab/PositionCommandTerm` | ObservationTerm (a `CommandTerm`) | `topic` (`position`; `geometry_msgs/PointStamped`), `timeout` (1.0 s, above zero; on the receive time), `target_frame` (required: the frame the policy expects), `components` (those written, in order, each at most once, default `[x, y, z]`), `neutral` (in `target_frame`, one value for each of `components`) or, instead, `controlled_frame` (the link the command moves, e.g. a hand: `neutral` is where it was in `target_frame` when the policy started or the command was lost, held until the next one; needs the kinematics) → the components in `target_frame`, stamped with the header stamp (the receive time when not set); `neutral` (stamped now) when absent, stale, gated or not finite; a message in another link of the robot is transformed on every cycle with the [kinematics](#kinematics) (`kinematics.enabled`), one in any other frame gives `neutral`; a user command. E.g. a `goal_position` term |
| `policy_framework_mjlab/QuaternionCommandTerm` | ObservationTerm (a `CommandTerm`) | `topic` (`orientation`; `geometry_msgs/QuaternionStamped`), `timeout`, `target_frame` (required), `components` (default `[w, x, y, z]`, the mjlab order; `[x, y, z, w]` for the one of the message; all four are needed), `neutral` or `controlled_frame` → the normalized quaternion, **w first** by default, its sign kept; otherwise as `PositionCommandTerm`, and `neutral` for a quaternion with a zero norm too |
| `policy_framework_mjlab/PoseCommandTerm` | ObservationTerm (a `CommandTerm`) | `topic` (`pose`; `geometry_msgs/PoseStamped`), `timeout`, `target_frame` (required), `components` (default `[x, y, z, qw, qx, qy, qz]`; all four of the quaternion or none, e.g. `[x, y, z]` to ignore the orientation), `neutral` or `controlled_frame` → the values of `PositionCommandTerm` then of `QuaternionCommandTerm`; `neutral` as a whole when either is written and invalid |

Source and executor `topic` parameters default to `~/<name>` (also when empty).

## mjlab policies

### MjlabPreprocessor

Builds the observation from the ONNX metadata exported by mjlab (`observation_names`,
`joint_names`, `default_joint_pos`, `command_names`):

| Term | Source |
|------|--------|
| `base_ang_vel` | `<imu_name>/angular_velocity.{x,y,z}` |
| `base_lin_acc` | `<imu_name>/linear_acceleration.{x,y,z}` |
| `imu_projected_gravity` / `projected_gravity` | gravity in the frame of `<imu_name>/orientation` |
| `base_lin_vel` | `<odometry_name>/linear.{x,y,z}` |
| `joint_pos` | `<joint>/position` − `default_joint_pos` |
| `joint_vel` | `<joint>/velocity` |
| `actions` | previous raw (unscaled) `actions` output |
| `command` (`command_names: motion`) | previous `joint_pos`, `joint_vel` outputs; robot state on the first step |
| `command` (otherwise) | `<velocity_command_name>/linear.x`, `linear.y`, `angular.z` |
| any name with `terms.<name>.type` set | the `ObservationTerm` plugin of that class |

Each term is its own block of `history × dim` values, oldest first; as mjlab's
`CircularBuffer`, the first step after a clear back-fills the whole history. The history length
is `obs size / single observation size`, the same for every term. A motion command is re-seeded
from the robot state on every activation.

**Extra inputs.** Every model input other than the observation is filled by an `ExtraInput`
plugin (base class `policy_framework_mjlab::ExtraInput`, no history). The one of input `<input>`
is `<policy>.extra_inputs.<input>.type` when set, else the built-in one of that name:

| Input | Built-in | Value |
|-------|----------|-------|
| `time_step` | `policy_framework_mjlab/TimeStepInput` | steps since activation |

`policy_framework_mjlab/DoubleParameterInput` fills any scalar input from a parameter: set
`<policy>.extra_inputs.<input>.type: policy_framework_mjlab/DoubleParameterInput`, with
parameters `value` (unset or `.nan`: the metadata default) and `metadata_default` (default
`reference_<input>`). It is latched on activation, so a
runtime change (`ros2 param set <node> <policy>.extra_inputs.<input>.value <v>`) applies to the
next motion. Any other input fails the configuration, unless `<policy>.unknown_extra_inputs` is
`ignore` (it then stays at zero).

**pal_mjlab exports** are recognised by their extra metadata:

| Metadata | Effect |
|----------|--------|
| `observation_joint_names` | joints of `joint_pos` / `joint_vel` (a subset of `joint_names`) |
| `observation_terms_dim` | checked against the size of every term |
| `observation_terms_history_length` | history length of each term (0, mjlab's "no history", is read as 1: the current frame only) |
| `goal_root_body` | the base link of the policy, wherever the IMU is mounted |

| Term | Source |
|------|--------|
| `imu_ang_vel` | `<imu_name>/angular_velocity.{x,y,z}` |
| `velocity_command` | `<velocity_command_name>/linear.x`, `linear.y`, `angular.z` |
| `base_ang_vel` (with `goal_root_body`) | angular velocity of the base in its axes: the gyroscope reading moved to the base with the kinematics |
| `base_projected_gravity` | gravity in the base frame, from the IMU orientation and the kinematics |

The base terms need `kinematics.enabled` and `imu_frame` (the URDF link of
the IMU).

### MjlabPostprocessor

Writes `<joint>/position = action_scale · action + default_joint_pos` (and `<joint>/velocity =
0`) for the metadata joints minus `excluded_joints` (e.g. passive joints). pal_mjlab exports
name the actuated joints themselves (`action_joint_names`; `excluded_joints` is then not used)
and their offsets (`action_offset`, else their default positions). `uncommanded_joints` are
joints that get no command and no gains, so that nothing claims them. Either their action is
ignored (see [Joints the robot does not have](#joints-the-robot-does-not-have)), or they have
no action: joints with metadata gains, held by their PD in training, that the policy observes
but does not drive, e.g. the arms of a legs-only policy. The metadata gains are one per
non-excluded joint; the action count tells the two cases apart:

```yaml
loco_v2700:
  model: loco/v2700
  uncommanded_joints: [arm_left_1_joint, arm_left_2_joint, arm_left_3_joint, arm_left_4_joint,
                       arm_right_1_joint, arm_right_2_joint, arm_right_3_joint, arm_right_4_joint]
```
 The policy's
`joint_stiffness`/`joint_damping` metadata gains are either
- written as `<joint>/stiffness` and `<joint>/damping` commands on every step
  (`gains_as_commands`, for `PdEffortExecutor`: they follow policy switches immediately, and
  are known before the first step so that the executor can hold the robot; missing gains are
  a configuration error), or
- sent as `gains.<joint>.p/.d` parameters of the `gains_controller` pid_controller each time
  the policy is activated, retried every 0.5 s until its parameter service is up (only the
  latest activated policy's gains when switching quickly; missing gains are logged and the
  controller's gains left untouched).

### Joints with a wrong encoder zero

`<policy>.default_joint_pos_offset.<joint>` (default 0) corrects the default position of a joint
whose encoder zero is wrong on one robot, without changing the model. It is the encoder reading
minus the true position. Both mjlab stages read it: it is subtracted from `joint_pos` (and from
the robot state that starts a motion `command`) and added to the position reference. The PD law
needs no correction, since its reference and its measurement then have the same error. Every
policy of the robot needs it, e.g. in a `config:=` file of the Kangaroo launch:

```yaml
policies: [loco_v1741, loco_v1740]
robot: &robot
  default_joint_pos_offset: {leg_left_4_joint: 0.0611}  # reads 0.0611 rad too high
loco_v1741: {<<: *robot, model: loco/v1741}
loco_v1740: {<<: *robot, model: loco/v1740}
```

An unknown joint or a non-finite value fails the configuration. Everything else still uses the
uncorrected reading: joint limits, kinematics, TF, and any homing motion, which needs the same
offset so that the joint does not jump when the policy starts.

### Observation term plugins

With `<policy>.terms.<term>.type` set, a term of the model's `observation_names` is computed by
that `ObservationTerm` plugin (parameters under `<policy>.terms.<term>.`) instead of the
built-in code, which replaces a built-in term or adds one `MjlabPreprocessor` does not know.
The preprocessor keeps the history and layout; the term writes its current value, and the step
waits while it is not `ready()`. E.g. the velocity command straight from its topic:

```yaml
loco:
  preprocessor: policy_framework_mjlab/MjlabPreprocessor
  terms:
    command:
      type: policy_framework_mjlab/TwistCommandTerm
      topic: /cmd_vel
```

Other policies take other parts of the Twist, e.g. a WBC's base velocity references, bounded
to the training range:

```yaml
    ref_base_lin_vel_b:
      type: policy_framework_mjlab/TwistCommandTerm
      topic: /cmd_vel
      components: [linear.x, linear.y, linear.z]
      range:
        linear.x: [-0.5, 0.5]
        linear.y: [-0.5, 0.5]
        linear.z: [-0.2, 0.2]
```

Topic terms share one subscription per topic on the host, across terms and policies (`~/x`
and its full name count as one topic; reading a topic with two message types fails
configuration). The host latches every topic once before each policy step, so terms on one
topic (e.g. the joint positions and velocities of one reference message) always read the same
message in a cycle. A `TwistSource` on the host (`sources: [cmd_vel]`) with the built-in
`command` term remains the way to put the command in the state store (the Kangaroo
configuration does this).

Topic terms need no input source and claim no state interface; keep data that exists as state
interfaces (joints, IMU) in the state store so the controller reads it in real time. A term can
also combine state entries with the kinematics, e.g. an IMU reading expressed in another link.
Fixed-size float data such as a height scan works as a term (validate its size in
`configure()`: only the total `obs` size is checked); do no non-real-time work (e.g. a TF
lookup) in `compute()` in a synchronous controller.

**Limitation: camera images are not supported as model inputs yet.** Terms only write the
single flat float32 `observation_input` (no separate `image [1,3,H,W]` input, no `uint8`), the
term-major history copied every cycle neither matches stacked image layouts nor scales to them,
and image decoding does not belong in the control loop. Planned: a per-term model input
(`terms.<term>.input`) with its own layout and history, and a `uint8` tensor type.

### ONNX metadata

`onnx_metadata` shows the metadata of an ONNX model, adds a field or replaces its value. It
needs the `onnx` Python module (`sudo apt install python3-onnx` or `pip install onnx`; it has no
rosdep key, so `rosdep install` does not install it).

```bash
# every field, or the raw value of one (more: only these)
ros2 run policy_framework_mjlab onnx_metadata show policy.onnx
ros2 run policy_framework_mjlab onnx_metadata show policy.onnx joint_names

# add or replace fields in the file itself, or in a copy with -o
ros2 run policy_framework_mjlab onnx_metadata set policy.onnx goal_root_body=pelvis_link
ros2 run policy_framework_mjlab onnx_metadata set policy.onnx "action_scale=0.5,0.5" -o new.onnx
```

The model can be a directory, resolved like `model_path`. `set` prints the old and new values and
warns when a comma separated field gets another number of values; it does not check that the
stages accept them. The network is not changed.

### Kangaroo example

```bash
# simulation (arm_type:=no-arm for robot_type:=lower_body)
ros2 launch kangaroo_mujoco kangaroo_mujoco.launch.py arm_type:=4dof moveit:=False
ros2 launch policy_framework_mjlab kangaroo_mjlab.launch.py mode:=controller use_sim_time:=true
# walk
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.6}}"
```

The models come from `models_dir`, by default the joint-level models of `pal_rl_policies`
(`share/pal_rl_policies/models/simple`). Without `loco_models`, `full_body_4dof` runs `loco_v1741`
alone; `lower_body` has no default model and imitations are only loaded when given.

Several versions are loaded side by side from comma-separated lists, one policy each, named
`loco_<version>` and `imitation_<version>`. The first loco version is active at start, and every
imitation returns to the loco policy that was running before it when its motion ends:

```bash
ros2 launch policy_framework_mjlab kangaroo_mjlab.launch.py robot_type:=full_body_4dof \
  loco_models:=v1741,v1740 imitation_models:=v30,v31 imitation_frames:=300,250
ros2 service call /policy_controller/switch_policy policy_framework_msgs/srv/SwitchPolicy "{policy_name: loco_v1740}"
ros2 service call /policy_controller/switch_policy policy_framework_msgs/srv/SwitchPolicy "{policy_name: imitation_v31}"
```

Or list them in a YAML policy config, with any names and per-policy settings, and pass it with
`config:=` (a path, or relative to `config/kangaroo/`). Each policy starts from the settings of
its task in `policies.yaml`, takes the model `<task>/<version>` under
`<models_dir>/<robot_type>`, then its own keys on top; the first one must be a loco policy:

```yaml
policies: [loco_v1741, imitation_v30]
loco_v1741:
  model: loco/v1741
imitation_v30:
  model: imitation/v30
  max_steps: 300  # the motion's frame count
```

```bash
ros2 launch policy_framework_mjlab kangaroo_mjlab.launch.py robot_type:=full_body_4dof \
  config:=examples/full_body_4dof_loco.yaml
```

| `mode` | What runs |
|--------|-----------|
| `controller` (default) | `policy_controller`: policy at 50 Hz, PD law (`PdEffortExecutor`) at 1 kHz into the joint efforts, gains of the active policy (`gains_as_commands`) |
| `controller_async` | the same with `async_inference: true` |
| `node` | `policy_node` publishes references (`MultiDofCommandExecutor`) to `rl_impedance_controller` (pid_controller, 1 kHz) |

| Launch argument | Default |
|-----------------|---------|
| `robot_type` | `full_body_4dof` (`lower_body`) |
| `models_dir` | `models/simple` of `pal_rl_policies` when installed; layout `<models_dir>/<robot_type>/<task>/<task>_<version>_mjlab` |
| `loco_models` | comma-separated versions; `v1741` for `full_body_4dof`, none for `lower_body` |
| `imitation_models` | comma-separated versions; none |
| `imitation_frames` | comma-separated steps of each imitation before returning to the previous loco policy (the motion's frame count), one per imitation model |
| `config` | empty; a policy config file instead of `loco_models`, `imitation_models` and `imitation_frames` (setting both is an error) |
| `activate_impedance_controller` | `True`; `False` loads and configures the controllers inactive |
| `use_sim_time` | `false`; `true` in simulation, in every mode: the controllers run without the real robot's safety checks (`safety.yaml`), whose state interfaces the simulation does not have; `policy_node` follows `/clock` |

The controller manager must be started with this workspace sourced to find the controller
plugin. In node mode the launch shuts down (unloading `rl_impedance_controller` when it was
spawned active) when the policy node exits. Configuration in `policy_framework_mjlab/config/kangaroo`: `policies.yaml`
(settings per policy kind, shared by both hosts; the launch makes one policy per version and,
in the controller modes, sets `gains_controller` to empty and `gains_as_commands` to true),
`policy_controller.yaml`, `policy_node.yaml`,
`<robot_type>_impedance.yaml` (pid_controller, node mode), `<robot_type>_fault_damping.yaml`
(`PdEffortExecutor` damping of the `DAMP` fault reaction for the joints of that robot type,
controller modes), `safety.yaml` (leg encoder
mismatch and actuator error or idle checks of the real robot, loaded in the controller modes
unless `use_sim_time:=true`; not in node mode yet, as no source of `policy_node` feeds these
entries, see [#45](https://github.com/saikishor/ros2_policy_framework/issues/45)).

## Writing plugins

- Derive from a base class in `policy_framework/interfaces/` (one header per kind, e.g.
  `interfaces/preprocessor.hpp`, `interfaces/observation_term.hpp`; `policy_framework/plugin_interfaces.hpp`
  includes them all except the observation terms) and export it with
  `PLUGINLIB_EXPORT_CLASS` and a description registered against `policy_framework`:
  `pluginlib_export_plugin_description_file(policy_framework plugins.xml)`.
- Parameters: generate_parameter_library with the plugin's prefix,
  `my_plugin::ParamListener(ctx.node, ctx.name).get_params()` reads `<ctx.name>.<param>`;
  `policy_framework::get_parameter<T>(ctx, "param", default)` for names only known at runtime.
  Refuse a typo among such per-name parameters with
  `policy_framework::unknown_parameter(ctx, "group", known_names)`, which returns the first
  override `<ctx.name>.<group>.<key>` naming none of them (`nested = true` for
  `<group>.<name>.<param>`).
- Register every state/command entry in `configure()`; in the cycle use only indices, and do
  not allocate, block or log every cycle.
- `Preprocessor::compute` and `ObservationTerm::ready` return false until their inputs arrived.
- `Preprocessor::observe` is called instead of `compute` while another policy is active: keep
  time-dependent memory (a history) current there.
- `Postprocessor::initial_commands` writes what is known before the first step (e.g. gains);
  `InterfaceExecutor::write_initial` computes the values that keep the robot still until then.
  `InterfaceExecutor::fault` computes the values of a fault reaction (`HOLD`, `DAMP`, `SAFE`;
  default: the safe values) and `supports_fault_reaction` says which ones the configuration
  allows (default: all but `HOLD` and `DAMP`) (`PolicyController` refuses to configure with one an executor does not support).
- A term that feeds a user command (a velocity command, a motion reference) derives from
  `CommandTerm<Msg>` (below): it handles the `CommandGate` (`safety_entry`, the
  `NEUTRAL_COMMANDS` fault reaction), a `timeout` above zero measured on the receive time (the
  only thing that catches an operator who stopped sending), a malformed command (a written
  value that is not finite gets the neutral command), the stamp and the user command flag, so
  a command term cannot forget them. An `InputSource` feeding commands (like `TwistSource`)
  does the gate, the timeout and the finite check itself.
- A `SafetyCheck` registers the state entries it reads in `configure()` and returns a `Verdict`
  from `check()`: `safe`, and when it is not, an optional `reaction`; it writes the reason only
  on failure (no allocation while it passes). Its reaction is configured per instance
  (`on_fault`); the `Verdict` may ask for another one among those `possible_reactions()` returns
  once configured. Both hosts run the safety checks on every cycle, before the policy.
- `InputSource` callbacks never touch the store: buffer the message (`LatestMessage`) and copy it
  in `read()`. An `InputSource` reports `receive_time()`, when its latest data arrived (0 before
  any), for `<source>.max_age`; `TopicSource` does it for a topic.
- Keep stamps flowing (see [Timestamps](#timestamps)). `policy_framework_mjlab` is a complete
  example.

A term fed by a custom message derives from `TopicTerm<Msg>`, which owns the subscription and
hands the latest message to the control cycle real-time safely. Its parameters are `topic`, and
`max_age` (seconds, default 0: off) with `max_age_on_fault` (`hold`, `damp`, `safe` or
`error`, default `error`): a fault when its latest message arrived longer ago, checked after
each policy step (a `CommandTerm` refuses a `max_age`: it has its `timeout`):

```cpp
using namespace policy_framework;

class MyTerm : public TopicTerm<my_msgs::msg::Foo>
{
public:
  MyTerm() : TopicTerm("foo") {}  // default topic
  double compute(const DataStore &, const TensorMap &, float * out) override
  {
    const auto in = latest();  // non-null: ready() is true once a message arrived
    out[0] = in.msg->a;  out[1] = in.msg->b;
    const auto & h = in.msg->header.stamp;   // stamp of the value: the header, else now
    return h.sec == 0 && h.nanosec == 0 ? now() : rclcpp::Time(h).seconds();
  }
protected:
  size_t configure_term(const PluginContext &, const ModelInfo &) override {return 2;}
};
```

A user command term derives from `CommandTerm<Msg>` instead, and only says how to write the
command and the neutral command; the base writes the neutral command without a message,
after its `timeout`, while the `CommandGate` is closed and when the command written is not
finite, stamps it, and flags it so that it does not count for the observation stamp:

```cpp
class HeadingCommand : public CommandTerm<std_msgs::msg::Float64>
{
public:
  HeadingCommand() : CommandTerm("heading", 0.5) {}  // default topic, default timeout (s)
protected:
  size_t configure_command(const PluginContext &, const ModelInfo &) override {return 1;}
  void write_command(const std_msgs::msg::Float64 & msg, const DataStore &, float * out) override
  {
    out[0] = static_cast<float>(msg.data);
  }
  void write_neutral(const DataStore &, float * out) override {out[0] = 0.0F;}
};
```

Export it with `base_class_type="policy_framework::ObservationTerm"`. A term reading the state
store derives from `ObservationTerm`, registers its entries in `configure()` and checks them in
`ready()`.

### Using the kinematics

`ctx.kinematics` (null unless enabled; `policy_framework/core/kinematics.hpp`, also usable on its
own, and from other code through `PolicyController::kinematics()`):

| Method | |
|--------|---|
| `Kinematics(urdf, joints = {}, excluded_joints = {}, use_mimic = false)` | Build the model |
| `joint_names()` | Order of the `q`/`v` vectors |
| `frame("pelvis")` | Link index; call while configuring (throws on unknown links) |
| `find_frame("pelvis")` | The same, empty on unknown links: for a link named by a message, when it changes |
| `update(q, v, stamp)` | Set the joint state, compute the forward kinematics of every frame |
| `transform(f)`, `transform(f, ref)` | Pose in the root link / in another link |
| `velocity(f, LOCAL\|ROOT_ALIGNED)` | Spatial velocity (linear, angular) |
| `world_orientation(f, imu_frame, imu_quaternion)` | Orientation in the world from a measured IMU orientation (read from the state by the term) |
| `world_angular_velocity(f, imu_frame, gyro)` | Angular velocity in the world, in the frame's axes, from a gyroscope on another link |
| `ready()`, `stamp()` | An update happened; its stamp (oldest joint input) |
| `with_lock(fn)` | Several reads from the same update |

In a term: `frame()` in `configure()`, `kinematics->ready()` in `ready()`, `stamp()` as the
stamp. Writer and readers share a `realtime_tools::prio_inherit_recursive_mutex`: `update()`
never waits (it skips the update while a reader holds the lock, the next update catches up),
and readers lock for a copy only. Use `with_lock()` for several reads from the same update.
The model a term gets always matches the state its step reads, also with `async_inference`
(see [Kinematics](#kinematics)).

### Timestamps

Every value carries the time its data was produced (seconds, node clock), to measure input
ages and the latency down to the commands:

| Data | Stamp |
|------|-------|
| State entry from a topic source | message header stamp; the time it is read when there is none (e.g. Twist) |
| State entry from a state interface | time it was read (interfaces carry no stamp) |
| Observation term | `ObservationTerm::compute()` return value: the header stamp, else now; built-in terms: oldest of their entries. A user command term (`CommandTerm`) is flagged `user_command` and stamped with the header stamp, else its receive time (its age is how long ago it arrived); the neutral command is stamped now |
| Term fed back from previous outputs (`actions`, motion command; a term returns `ObservationTerm::kFromPreviousOutputs`) | previous observation stamp, flagged `from_previous_outputs` |
| Observation (`PolicyPipeline::observation_stamp()`) | oldest input stamp, feedback terms and user commands excluded |
| Command entry | observation stamp of the step that computed it |

A preprocessor reports `input_stamps()` (per term for mjlab, per entry for
`ConcatPreprocessor`), a postprocessor writes the stamp it receives on every command. The
controller publishes the age of each step's observation as introspection (see Introspection);
the node does not publish stamps (`MultiDOFCommand` has no header). Header stamps compare only
when publishers use the node's clock.

User commands do not count for the observation stamp: a command is held until its own timeout
(a joystick at 10 Hz is up to 100 ms old while driving, a motion reference may be sent once),
so it is old by design. Counted, the slowest command would make the observation look old and
hide a stale sensor behind it; `safety.max_input_age` could then not be tighter than the
slowest command. Their stamps are still reported in `input_stamps()`, and an operator who
stopped sending is caught by the command's timeout.

## Documentation

The concept pages in [`docs/`](docs/index.rst) are reStructuredText for Sphinx, with Graphviz
diagrams, rendered with the Read the Docs theme.

To build and browse them locally, run these from the repository root:

```bash
# one-time setup: Graphviz for the diagrams, Sphinx and the theme in a virtualenv
sudo apt install graphviz
python3 -m venv ~/.venvs/sphinx
~/.venvs/sphinx/bin/pip install sphinx sphinx-rtd-theme

# build the HTML pages (add -W to turn warnings into errors)
~/.venvs/sphinx/bin/sphinx-build -b html docs docs/_build/html

# serve them, then open http://localhost:8000
python3 -m http.server 8000 -d docs/_build/html
```

To rebuild the pages and reload the browser whenever a `.rst` file is saved, run this instead:

```bash
~/.venvs/sphinx/bin/pip install sphinx-autobuild
~/.venvs/sphinx/bin/sphinx-autobuild docs docs/_build/html --port 8000
```

The output in `docs/_build/` is ignored by git.

The [`docs` workflow](.github/workflows/docs.yml) builds the pages with `-W` on every push and pull
request, and publishes them to GitHub Pages from `main` (the repository's Pages source must be set
to "GitHub Actions").

## Tests

```bash
colcon build && colcon test && colcon test-result --verbose
# also run every shipped pal mjlab model through the mjlab stages:
PAL_POLICY_MODELS_DIR=<pal_rl_policies>/share/pal_rl_policies/models colcon test
```

The ONNX test models are generated by `policy_framework/test/fixtures/models/generate_test_models.py`.
