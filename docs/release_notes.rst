Release notes
=============

Changes merged through pull requests, grouped by topic. Every entry links to its pull request.
The packages are at version 0.1.0 and no release has been tagged yet, so everything below is
unreleased.

Unreleased
----------

The first version (September to November 2026, before pull requests were used) brought the
``DataStore``, the plugin base classes, ``PolicyPipeline`` with runtime policy switching, the
``OnnxInference`` plugin, the topic sources and executors, ``PolicyRunner``, the standalone
``policy_node``, ``PolicyController`` for ros2_control, the ``policy_framework_mjlab`` package
and the Kangaroo configurations and launch files.

Breaking changes
^^^^^^^^^^^^^^^^

- ``SafetyCheck::check()`` returns a ``Verdict`` instead of a ``bool``, so a check can ask for
  its fault reaction while running :pr:`14`.
- Input sources written outside this repository must report their receive time for the
  per-source ``max_age`` :pr:`19`.
- ``MotionGoalTerm`` and the ``pal_motion_msgs`` dependency are removed :pr:`27`.
- The files of ``policy_framework`` are grouped by role (``interfaces/``, ``core/``, ...), which
  changes the include paths :pr:`29`.
- ``MockFault`` and ``SwitchPolicy`` move to the new ``policy_framework_msgs`` package
  :pr:`34`.
- ``PdEffortExecutor`` takes ``fault_damping`` :pr:`49` and ``effort_limits`` :pr:`78` per
  joint name instead of as arrays ordered like ``joints``.
- ``PolicyRunner::stale_input()`` is renamed ``stale_inputs()`` and returns every stale input
  :pr:`57`.
- Method renames: ``reset()`` of the preprocessor, postprocessor and observation terms is
  ``activate()``, and ``InterfaceExecutor::hold()`` is ``write_initial()`` :pr:`58`.
- An mjlab extra ONNX input other than ``time_step`` needs ``<policy>.extra_inputs.<input>.type``
  or fails the configuration, unless ``unknown_extra_inputs`` says otherwise :pr:`41`.
- Configurations that used to be accepted silently are now refused at configure time:
  ``persist`` with ``on_fault: log`` :pr:`66`, an interface executor matching no command entry
  :pr:`84`, ``max_steps`` or ``interruptible: false`` on the default policy :pr:`86`,
  ``safety.joint_position_limits`` covering no joint :pr:`88`, and mjlab ``terms.`` /
  ``extra_inputs.`` overrides naming nothing in the model :pr:`91`.
- ``PolicyController`` refuses to activate on a NaN state interface or an already failing safety
  check (``check_on_activation``, default ``true``) :pr:`72`.

Safety
^^^^^^

- ``SafetyCheck`` plugin interface with the ``StateBoundsCheck`` :pr:`8` and ``JumpCheck``
  :pr:`9` plugins.
- ``SafetyMonitor`` for tilt, joint position limits and input age :pr:`10`.
- Fault reactions in the interface executors :pr:`11`, the ``neutral_commands`` reaction and a
  hysteresis for ``StateBoundsCheck`` :pr:`12`, and the ``log`` reaction :pr:`54`.
- A non-finite model output is a failed policy step :pr:`13`.
- The runner runs the safety checks and ``policy_node`` reacts to faults :pr:`15`;
  ``PolicyController`` reacts to faults :pr:`16`.
- User commands are left out of the input age, with a ``CommandTerm`` base for command terms
  :pr:`17`.
- ``max_age`` per input source :pr:`19` and per observation term, with the age of each input
  published :pr:`20`, tested end to end :pr:`21`.
- ``MockSafetyCheck`` plugin to inject faults from a topic :pr:`22`.
- ``disabled_safety_checks`` per policy :pr:`23`.
- Latched ``~/safety_status`` topic listing the failing checks :pr:`38`.
- ``EncoderMismatchCheck`` :pr:`39` and ``StateValueCheck`` :pr:`43` plugins.
- ``~/reset_safety`` service to recover latched faults without reactivating :pr:`42`.
- Every safety check runs and reports every fault, the most severe reaction is acted on
  :pr:`55`; the status names every failing joint and stale input :pr:`57`.
- The safety monitor checks fail on non-finite readings :pr:`79`.
- ``JumpCheck`` evaluates every entry, also after a failing one :pr:`82`.
- ``SafetyMonitor::check()`` no longer allocates while a joint is out of its limits :pr:`89`.

Policies and switching
^^^^^^^^^^^^^^^^^^^^^^

- ``~/list_policies`` service and ``~/active_policies`` topic :pr:`35`.
- A ``max_steps`` policy returns to the policy that was running before it, not the first one
  :pr:`52`.
- An accepted policy switch is kept: the first pending one wins over the ``max_steps`` return
  :pr:`81`.
- A switch that could not take effect (inactive host, latched stop, policy already active) is
  refused :pr:`85`.

Inference and timing
^^^^^^^^^^^^^^^^^^^^

- ``warm_start`` option for ``OnnxInference`` :pr:`60`.
- Multi-threaded inference with CPU pinning of the inference and ONNX Runtime threads
  :pr:`70`; the async inference handler logs through a child logger :pr:`77`.
- Per-stage timing on a controller-local introspection topic :pr:`31`, and the duration of
  every item of the ``PolicyController`` update :pr:`33`.

Robot state and kinematics
^^^^^^^^^^^^^^^^^^^^^^^^^^

- Wait for NaN state interfaces at startup, and log why a policy step failed :pr:`48`.
- Run policies on robots without some of their joints :pr:`61`.
- ``kinematics.excluded_joints`` :pr:`67` and ``kinematics.use_mimic`` :pr:`68`.
- Log the missing inputs while a policy waits for data :pr:`71`.
- ``state_interface_remap`` in ``policy_controller`` to read a state entry from another state
  interface :pr:`73`.

mjlab
^^^^^

- An observation history length of 0 means the current frame only :pr:`7`.
- Extra ONNX inputs are handled through plugins (``TimeStepInput``, ``DoubleParameterInput``)
  :pr:`41`.
- ``MjlabPostprocessor`` accepts uncommanded joints that have no action :pr:`69`.
- Topic term subscriptions are shared per topic and latched once per step :pr:`74`.
- ``TwistCommandTerm`` writes chosen Twist components with optional bounds :pr:`75`.
- Headerless commands are stamped with their receive time :pr:`25`.
- A non-finite twist command is read as zero velocity :pr:`83`.

Kangaroo configuration
^^^^^^^^^^^^^^^^^^^^^^

- The velocity command is read from one shared ``TwistSource`` :pr:`36`.
- Leg encoder and actuator safety configuration :pr:`44`.
- Policy config file for ``kangaroo_mjlab`` with models loaded from ``pal_rl_policies``
  :pr:`47`.

Fixes
^^^^^

- ``PolicyController`` releases its runner, executors and inference thread on cleanup :pr:`90`.
- ``PdEffortExecutor`` starts with no held position instead of 0 :pr:`93`.
- Flaky topic term and policy node tests fixed at their cause :pr:`98`.

Build and code quality
^^^^^^^^^^^^^^^^^^^^^^

- Full Apache 2.0 license header in all source files :pr:`28`.
- ``ros2_control_cmake`` compiler options plus stricter warnings :pr:`30`, with
  ``-Werror=uninitialized`` added only once :pr:`92`.
- Messages formatted with ``fmt`` :pr:`40`.
- Shared check of per-name parameter overrides naming nothing known
  (``policy_framework::unknown_parameter``) :pr:`96`.
- Internal cleanups :pr:`94`, :pr:`95`.

Documentation
^^^^^^^^^^^^^

- Docs reviewed and aligned with the code :pr:`24`, :pr:`37`, :pr:`59`, with readable diagrams
  :pr:`59` and clearer section titles :pr:`62`.
- Features page :pr:`26`.
- Parameters page generated from the ``generate_parameter_library`` YAML files :pr:`63`, with
  defaults and code-declared parameters :pr:`64`; docs CI fix :pr:`76`.
- This release notes page :pr:`99`.
