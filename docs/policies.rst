Policies and switching
======================

Several policies can be loaded at once, for example one that walks and one that plays a jump
motion. Exactly one is *active* at any time. The others stay loaded and ready, so switching
never loads a model; a switch only activates the policy's stages (``activate()``, which for
mjlab also sends the new gains), logs a line and publishes ``~/active_policies``.

.. code-block:: yaml

   policies: [loco, imitation]     # the first one is the default
   loco:
     preprocessor: policy_framework_mjlab/MjlabPreprocessor
     postprocessor: policy_framework_mjlab/MjlabPostprocessor
     model_path: /path/to/loco
   imitation:
     preprocessor: policy_framework_mjlab/MjlabPreprocessor
     postprocessor: policy_framework_mjlab/MjlabPostprocessor
     model_path: /path/to/jump
     max_steps: 147          # the length of the motion; then back to 'loco'
     interruptible: false    # cannot be switched away from while it plays

Switching
---------

A switch is requested with the ``~/switch_policy`` service of the host, from any thread. It
is applied at the beginning of the next step, so one step never mixes two policies. Until
then it is pending, and a second request is refused ("already pending"; retry once it is
applied, one policy period later): an accepted switch always runs.

A request is refused while the host is inactive, or while a safety stop (``hold``,
``damp``, ``safe``, or ``error`` in the node) is latched: the policy does not step then, and
the next activation or ``~/reset_safety`` starts over from the default policy anyway, so
an accepted switch would be lost. ``neutral_commands`` and ``log`` do not refuse it, since
the policy keeps running. Requesting the policy that is already active succeeds and changes
nothing.

.. graphviz::

   digraph switching {
     rankdir=LR;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     start [shape=point];
     loco [label="loco\n(default policy)"];
     imitation [label="imitation\nmax_steps: 147\ninterruptible: false"];
     start -> loco [label="host activated"];
     loco -> imitation [label="switch_policy(imitation)"];
     imitation -> loco [label="after 147 steps"];
     imitation -> imitation [label="switch_policy(...)\nrejected"];
     loco -> loco [label="switch_policy(loco)\nno change"];
     imitation -> loco [label="host reactivated or safety\nreset after a stop\n(bypasses interruptible)", style=dashed];
   }

Three per-policy parameters shape this:

``max_steps``
   After this many steps the pipeline returns by itself to the policy it interrupted (the
   default, first, policy after an activation or a safety reset); switching from one such
   motion to another keeps the original one to return to. A switch accepted during the last
   step wins over this return; once the return is pending, a request is refused until it is
   applied. It is refused on the first (default) policy, which has nothing to return to. Use it
   for a motion of a known length.

``interruptible``
   When false, switch requests are rejected while the policy is active. Use it for a motion
   that must not be cut short, such as a jump. It is refused on the first (default) policy,
   which no switch could then leave.

``transition_time``
   Seconds over which the commands ramp to this policy's commands when it takes over
   (default 0: at once). See below.

A fourth one, ``disabled_safety_checks``, skips some safety checks while the policy is active,
for instance a joint velocity bound during a jump; see :ref:`checks-per-policy`.

What is loaded and what runs
----------------------------

The ``~/list_policies`` service (``policy_framework_msgs/srv/ListPolicies``) returns the
loaded policies in the order of ``policies``, the first being the default, with their stage
plugins, ``max_steps`` and ``interruptible``.

The ``~/active_policies`` topic (``policy_framework_msgs/msg/ActivePolicies``) holds the
policies being run. It is an array so that it can list several policies running at once;
today it holds exactly one. It is published from the step when the active policy changes
(a switch, the end of a ``max_steps`` motion, a reactivation of the host, a safety reset after
a latched stop) — only when the active policy really changes — first at the first step after
the host is configured. It is latched
(transient local, depth 1): a subscriber with a transient local QoS gets the current value
when it joins, and the value
stays while no step runs (host inactive, latched fault).

.. code-block:: bash

   ros2 service call /policy_controller/list_policies policy_framework_msgs/srv/ListPolicies
   ros2 topic echo --qos-durability transient_local /policy_controller/active_policies

Transitions
-----------

Two policies rarely agree on where the joints should be at the moment of a switch, and a
policy's first commands after activation rarely match where the robot stands. With
``transition_time`` the executors do not jump: what they read moves linearly, in that time,
from the commands they had to the new policy's commands.

.. graphviz::

   digraph transition {
     rankdir=LR;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     policy [label="Active policy\n(commands)"];
     blend [label="Command blender\nstart → policy commands\nover transition_time", fillcolor="#fff6d9"];
     execs [label="Executors"];
     policy -> blend -> execs;
   }

- The ramp starts from the commands the executors had, and after an activation from the
  measured joint positions (the hold).
- Every command is blended: positions, velocities and the gains of ``PdEffortExecutor``.
- The policy keeps running during the ramp; the ramp ends at its latest commands, wherever
  they moved meanwhile.
- In the controller the ramp advances on every update, so it is smooth even at a 50 Hz policy
  rate. It also works with ``async_inference``: it starts when the new policy's first commands
  are collected.
- A fault reaction (``hold``, ``damp``, ``safe``, ``error``) takes over at once, without a
  ramp; the next activation starts a new ramp from the measured joint positions.
  ``neutral_commands`` keeps the policy running, so its ramp goes on.

A model-free policy
-------------------

A policy does not need a model. ``NullInference``, ``NullPreprocessor`` and
``FixedPosePostprocessor`` make one that commands a fixed pose. With a ``transition_time`` it
is the stand-up or stand-by state other frameworks implement as a state machine:

.. code-block:: yaml

   policies: [stand, walk]         # stand first: the robot stands up on activation
   stand:
     inference: policy_framework/NullInference
     preprocessor: policy_framework/NullPreprocessor
     postprocessor: policy_framework/FixedPosePostprocessor
     joints: [leg_left_1_joint, leg_left_2_joint]
     positions: [0.0, -0.3]
     stiffness: [150.0, 150.0]     # optional, for PdEffortExecutor
     damping: [5.0, 5.0]
     transition_time: 2.0          # from where the robot lies to the pose in 2 s
   walk:
     preprocessor: policy_framework_mjlab/MjlabPreprocessor
     postprocessor: policy_framework_mjlab/MjlabPostprocessor
     model_path: /path/to/walk
     transition_time: 0.5

``switch_policy`` then moves between standing and walking, each way in its own time.

What a policy remembers
-----------------------

A policy has memory: the outputs of its previous step, and the history of its observation
terms. What happens to that memory at each event matters, because a model reacts badly to a
past it never saw in training.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Event
     - Effect on the policy's memory
   * - The host is activated, or its safety is reset after a latched stop
     - Every policy is marked to be **cleared**, and the default policy becomes active. Each
       policy is cleared when it next becomes active: previous outputs set to zero, history
       forgotten. The first step after a clear fills the whole history with the current
       values, as training does after an environment reset.
   * - The policy becomes active
     - It is **activated** (``activate()``): per-activation state starts over (the step counter, the alignment of
       a motion). Its history is kept.
   * - Another policy is active
     - It **observes** every step, before the active policy's step, with its own previous
       outputs: its history keeps following the robot, without running the model. An mjlab
       policy starts observing only once it has run since it was last cleared: before that
       it has no history to keep current.

The third row is the important one. While the jump plays, the walking policy keeps recording
what the robot does. When the jump ends, the walking policy resumes with a history of the
last moments of the jump, which is the real recent past, instead of a history frozen from
before the jump.

.. graphviz::

   digraph memory {
     rankdir=LR;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     state [label="State store", shape=cylinder, fillcolor="#fff6d9"];
     subgraph cluster_active {
       label="Active policy"; style="rounded,dashed"; fontname="Helvetica";
       a_pre [label="compute()\nhistory + observation"];
       a_inf [label="Inference"];
       a_post [label="Postprocessor"];
       a_pre -> a_inf -> a_post;
     }
     subgraph cluster_inactive {
       label="Every other policy"; style="rounded,dashed"; fontname="Helvetica";
       i_pre [label="observe()\nhistory only\n(before the active step)", fillcolor="#f3e9fb"];
       i_out [label="its previous\noutputs", shape=note, fillcolor="#f2f2f2"];
       i_out -> i_pre;
     }
     commands [label="Command store", shape=cylinder, fillcolor="#fff6d9"];
     state -> a_pre;
     state -> i_pre;
     a_post -> commands;
     a_inf -> a_pre [label="previous outputs\n(next step)", style=dashed, constraint=false];
   }

Gains follow the policy
-----------------------

Different policies are usually trained with different joint gains. Each mjlab policy carries
its gains in the model file, and they are applied when the policy becomes active. See
:doc:`mjlab` for the two ways they reach the joint loop.
