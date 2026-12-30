mjlab policies
==============

``policy_framework_mjlab`` runs policies trained with mjlab and exported to ONNX. The export
stores, next to the network, *metadata* describing how it must be used: the joints, the
observation terms, the action scale, the gains. The two stages of this package read that
metadata, so a policy needs almost no configuration: point ``model_path`` at the file, or at
a directory holding it (its first ``.onnx`` file by name is used).

.. graphviz::

   digraph mjlab {
     rankdir=TB;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     onnx [label="ONNX file\nnetwork + metadata", shape=note, fillcolor="#fff6d9"];
     pre [label="MjlabPreprocessor\nobservation_names, command_names,\njoint_names, defaults\n(+ pal_mjlab keys)"];
     inf [label="OnnxInference"];
     post [label="MjlabPostprocessor\naction_scale, defaults,\nstiffness, damping\n(+ action_joint_names, action_offset)"];
     onnx -> pre [style=dashed, label="metadata"];
     onnx -> inf [style=dashed, label="network"];
     onnx -> post [style=dashed, label="metadata"];
     pre -> inf [label="obs"];
     inf -> post [label="actions"];
   }

To see that metadata, or to add a field or replace its value without exporting the model again,
use ``onnx_metadata`` (it needs the ``onnx`` Python module, e.g. from ``python3-onnx``):

.. code-block:: bash

   ros2 run policy_framework_mjlab onnx_metadata show policy.onnx
   ros2 run policy_framework_mjlab onnx_metadata set policy.onnx goal_root_body=pelvis_link -o new.onnx

Without ``-o`` the file itself is modified. A host reads the metadata when it is configured, so
a change applies from the next configuration.

Building the observation
------------------------

The metadata lists the observation terms in order (``observation_names``). The preprocessor
creates one *term* object per name. Each step, every term writes its current value; the
preprocessor keeps the history and lays everything out in the input tensor.

.. graphviz::

   digraph observation {
     rankdir=TB;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     state [label="State store", shape=cylinder, fillcolor="#fff6d9"];
     prev [label="Previous outputs", shape=cylinder, fillcolor="#fff6d9"];
     topic [label="Velocity policy: state store\n(TwistSource) or a topic\n(TwistCommandTerm)", shape=plaintext, fillcolor=none];
     motion [label="Motion policy: previous\njoint_pos + joint_vel outputs", shape=plaintext, fillcolor=none];
     t1 [label="base_ang_vel\ncurrent value (3)"];
     t2 [label="joint_pos\ncurrent value (n)"];
     t3 [label="actions\ncurrent value (m)"];
     t4 [label="command\ncurrent value\n(3, or 2n for a motion)"];
     h [label="History of each term\noldest ... newest", fillcolor="#f3e9fb"];
     obs [label="obs tensor\n[ base_ang_vel history | joint_pos history | actions history | command history ]",
          fillcolor="#e8f5e9"];
     state -> t1;
     state -> t2;
     prev -> t3;
     topic -> t4;
     motion -> t4;
     t1 -> h; t2 -> h; t3 -> h; t4 -> h;
     h -> obs;
   }

Three things are worth knowing about this layout:

- **Term-major.** The tensor holds all the frames of the first term, then all the frames of
  the second term, and so on. Within a term the oldest frame comes first.
- **Back-fill.** On the first step after a clear, the whole history of each term is filled
  with its current value. mjlab does the same after an environment reset.
- **History length.** For mjlab exports it is the same for every term, deduced from the size
  of the input. pal_mjlab exports give one length per term.

Observation terms
-----------------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Term
     - Value
   * - ``base_ang_vel``, ``imu_ang_vel``
     - Angular velocity measured by the IMU
   * - ``base_lin_acc``
     - Linear acceleration measured by the IMU
   * - ``projected_gravity``, ``imu_projected_gravity``
     - Direction of gravity in the IMU frame, from the IMU orientation
   * - ``base_projected_gravity``
     - Direction of gravity in the base frame (pal_mjlab, see below)
   * - ``base_lin_vel``
     - Linear velocity from an odometry source
   * - ``joint_pos``
     - Joint positions minus their default positions (see :ref:`wrong-encoder-zero`)
   * - ``joint_vel``
     - Joint velocities
   * - ``actions``
     - The raw action of the previous step
   * - ``command``, ``velocity_command``
     - The velocity the user asks for: forward, sideways, turning
   * - ``command`` of a motion policy (``command_names`` is ``motion``)
     - The joint positions and velocities the policy itself predicted at the previous step;
       the measured joint state on the first step after it becomes active

Any term of the model's ``observation_names`` can be replaced, and one with no built-in
provided, without touching the preprocessor (a ``terms.<name>`` not in ``observation_names``
fails the configuration, as a likely typo): set
``<policy>.terms.<name>.type`` to an ``ObservationTerm`` plugin, e.g. to read the velocity
command straight from its topic:

.. code-block:: yaml

   loco:
     terms:
       command:
         type: policy_framework_mjlab/TwistCommandTerm
         topic: /cmd_vel
         timeout: 1.0

By default it writes linear.x, linear.y and angular.z. ``components`` picks other Twist
components, in order, and ``range.<component>: [min, max]`` clamps a component to its range
(e.g. the training range; a component without one is not clamped, and a range of a component
not in ``components`` fails configuration):

.. code-block:: yaml

   wbc:
     terms:
       ref_base_ang_vel_b:
         type: policy_framework_mjlab/TwistCommandTerm
         topic: /cmd_vel
         components: [angular.x, angular.y, angular.z]
         range:
           angular.x: [-0.52, 0.52]
           angular.y: [-0.52, 0.52]
           angular.z: [-0.78, 0.78]

Topic terms share one subscription per topic on the host, across terms and policies, latched
once before each policy step: terms on one topic read the same message in a cycle. To put the
command in the state store instead, use one ``TwistSource`` on the host (``sources:
[cmd_vel]``) and leave the built-in ``command`` term; the source name must match the
preprocessor's ``velocity_command_name`` (default ``cmd_vel``). The Kangaroo configuration does
this.

``policy_framework_mjlab/ScalarTerm`` writes one value set by the operator: its ``value``
parameter or, when ``topic`` is set, a ``std_msgs/Float64`` topic; the latest of the two is used
from the next cycle on, with no timeout. ``value`` is NaN (unset) by default: the term is not
ready, so the policy does not step and reports it missing, until a finite value is set by
either. Once set, a non-finite value is refused, so it cannot be unset. It is not a
``TopicTerm``: its topic is its own subscription, neither shared nor latched, and it has no
``max_age``. E.g. a ``payload_mass``
term (kg carried by the robot), here starting with no payload:

.. code-block:: yaml

   loco_payload:
     terms:
       payload_mass:
         type: policy_framework_mjlab/ScalarTerm
         value: 0.0
         topic: /payload_mass

.. code-block:: bash

   ros2 param set <node> loco_payload.terms.payload_mass.value 2.0
   ros2 topic pub --once /payload_mass std_msgs/msg/Float64 "{data: 2.0}"

These terms are user commands read from a stamped message, e.g. a goal:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Term (``policy_framework_mjlab/``)
     - Message (default topic)
     - Values (default ``components``)
   * - ``PositionCommandTerm``
     - ``geometry_msgs/PointStamped`` (``position``)
     - x, y, z
   * - ``QuaternionCommandTerm``
     - ``geometry_msgs/QuaternionStamped`` (``orientation``)
     - w, x, y, z
   * - ``PoseCommandTerm``
     - ``geometry_msgs/PoseStamped`` (``pose``)
     - x, y, z, qw, qx, qy, qz

.. code-block:: yaml

   reach:
     terms:
       goal_position:
         type: policy_framework_mjlab/PositionCommandTerm
         topic: /goal_position
         timeout: 1.0
         target_frame: base_link
         neutral: [0.0, 0.0, 0.0]

They derive from ``CommandTerm``, like ``TwistCommandTerm``. The policy does not wait for a
message: ``neutral`` is written before the first one, once the last one was received longer ago
than ``timeout``, while user commands are ignored (``safety_entry`` or the ``neutral_commands``
reaction, :doc:`safety`) and when a written value is not finite. So a goal sent once is dropped after
``timeout``: publish it continuously, or raise ``timeout``.

``target_frame`` is required: the frame the policy was trained to get the command in. A message
whose ``header.frame_id`` is ``target_frame`` is written as received, also when that is not a link
of the robot (e.g. ``odom``). One in another link of the robot is transformed with the shared model
(:doc:`kinematics`, ``kinematics.enabled: true``), if ``target_frame`` is a link too. Any other
frame, an empty one included, gives ``neutral`` and is logged once; so does a transform before the
first joint state. There is no TF lookup.

The transform uses the current joint state on every cycle, not the one at the header stamp: a goal
stays fixed to the frame of its message. A goal in the frame of a camera on the head moves when the
head does, until the next message; publish it in the base frame if it must not.

``components`` picks the values to write, in the order the policy was trained with, by default all
those of the table. Each can be listed once, and ``neutral`` has one value for each. E.g. a goal on
the ground plane:

.. code-block:: yaml

   reach:
     terms:
       goal_position:
         type: policy_framework_mjlab/PositionCommandTerm
         topic: /goal_position
         target_frame: base_link
         components: [x, y]
         neutral: [0.0, 0.0]

The whole message is transformed first: x and y are those in ``target_frame``, also when the frame
of the message is tilted.

``neutral`` is in ``target_frame`` and in the order of ``components``. It has no default, since no
value is neutral for every goal: zeros keep the robot in place when the goal is relative to its
base, but send it to the origin of a fixed frame. Choose one that is safe to reach at any time.

When there is none, e.g. for a hand that follows a teleoperation device, set ``controlled_frame``
instead, the link the command moves:

.. code-block:: yaml

   reach:
     terms:
       goal_position:
         type: policy_framework_mjlab/PositionCommandTerm
         topic: /goal_position
         target_frame: base_link
         controlled_frame: hand_link

The neutral command is then where that link is in ``target_frame``, taken when the policy
starts and each time the command is lost, for any of the reasons above. It is held until the next
command: the hand stops where it is, rather than moving to a default position. It needs the model
(``kinematics.enabled: true``) with both links, and the policy waits for the first joint state.
The joints between the two links must be in the model: one that is left out counts as zero
(:doc:`kinematics`), and the held position would be wrong. Setting both ``neutral`` and
``controlled_frame``, or neither, fails configuration.

The next command is written as received, however far it is from the held position: limit the speed
of the commands in the node that sends them.

Quaternions, ``neutral`` included, are normalized. By default they are written w first, the order
of mjlab, not the one of the ROS message: set ``components: [x, y, z, w]`` for the latter
(``[x, y, z, qx, qy, qz, qw]`` for a pose). The four values must be listed, since a part of a
quaternion is no rotation; a pose can also go without any of them, e.g. ``[x, y, z]``, and its
orientation is then ignored. Their sign is kept (q and -q are the same rotation); a transform turns
them by the shortest rotation between the two frames. One with a zero norm gives the neutral
command, like a non-finite value. The orientation held for ``controlled_frame`` has the sign closest
to the last command.

Extra inputs
------------

Every model input other than the observation (``observation_input``) is filled by an
``ExtraInput`` plugin: ``<policy>.extra_inputs.<input>.type`` when set, else the built-in one of
that name. An input with neither fails the configuration, unless
``<policy>.unknown_extra_inputs`` is ``ignore`` (it then stays at zero).

.. list-table::
   :header-rows: 1
   :widths: 25 35 40

   * - Input
     - Built-in
     - Value
   * - ``time_step``
     - ``policy_framework_mjlab/TimeStepInput``
     - The steps since the policy became active

Shipped plugins, usable for any input through ``<policy>.extra_inputs.<input>.type``:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Plugin
     - Value
   * - ``policy_framework_mjlab/TimeStepInput``
     - The steps since the policy became active
   * - ``policy_framework_mjlab/DoubleParameterInput``
     - ``<policy>.extra_inputs.<input>.value``; unset: the ``reference_<input>`` metadata
       (``metadata_default`` to change the key)

``DoubleParameterInput`` fits any scalar input. Its value is taken when the policy becomes
active, so a running motion keeps it and a change at runtime applies to the next one:

.. code-block:: yaml

   imitation_v30:
     extra_inputs:
       <input>:
         type: policy_framework_mjlab/DoubleParameterInput

.. code-block:: bash

   ros2 param set /policy_node imitation_v30.extra_inputs.<input>.value 0.45

pal_mjlab exports
-----------------

pal_mjlab adds metadata that the stages recognise:

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Metadata
     - Meaning
   * - ``observation_joint_names``
     - The joints the policy observes, when it does not observe all of them
   * - ``action_joint_names``, ``action_offset``
     - The joints the policy drives, and the offset of each action
   * - ``observation_terms_dim``
     - The size of each term, checked against what the terms produce
   * - ``observation_terms_history_length``
     - The history length of each term
   * - ``goal_root_body``
     - The link the policy calls its *base*
   * - ``reference_<input>``
     - The default of a ``DoubleParameterInput`` input whose ``value`` is unset

The last one matters because the IMU is not always mounted on the base. With
``goal_root_body`` set, the terms ``base_ang_vel`` and ``base_projected_gravity`` describe
that link: the IMU measurement is moved to it with the :doc:`kinematics`. This needs
``kinematics.enabled`` and the parameter ``imu_frame`` (the URDF link of the IMU).
``base_projected_gravity`` cannot be used without ``goal_root_body``.

From actions to commands
------------------------

The postprocessor writes, for each joint the policy drives (``action_joint_names``, or the
metadata joints minus ``excluded_joints``)::

   <joint>/<position_interface> = action_scale * action + offset
   <joint>/<velocity_interface> = 0      (not written when velocity_interface is empty)

``position_interface`` and ``velocity_interface`` default to ``position`` and ``velocity``.

Joints listed in ``uncommanded_joints`` get nothing written, so that no executor claims
them: see :ref:`missing-joints`. They may also have no action: joints with metadata gains
(held by their PD in training) that the policy observes but does not drive, e.g. the arms of
a legs-only policy. The metadata gains are then one per non-excluded joint, and the action
count tells the two cases apart (as many actions as non-excluded joints: the uncommanded
joints have one; as many as the others: they have none)::

   loco:
     uncommanded_joints: [arm_left_1_joint, arm_left_2_joint, arm_left_3_joint, arm_left_4_joint,
                          arm_right_1_joint, arm_right_2_joint, arm_right_3_joint,
                          arm_right_4_joint]

These are *references* for a joint PD loop. The gains of that loop are part of the policy
(``joint_stiffness``, ``joint_damping`` in the metadata) and reach it in one of two ways:

.. graphviz::

   digraph gains {
     rankdir=LR;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     post [label="MjlabPostprocessor\ngains of the policy"];
     subgraph cluster_a {
       label="gains_as_commands (e.g. Kangaroo controller modes)"; style="rounded,dashed"; fontname="Helvetica";
       cmd [label="Command entries\n<joint>/stiffness\n<joint>/damping", shape=cylinder, fillcolor="#fff6d9"];
       pd [label="PdEffortExecutor\nPD law, every update", fillcolor="#e8f5e9"];
       cmd -> pd;
     }
     subgraph cluster_b {
       label="gains_controller (e.g. Kangaroo node mode)"; style="rounded,dashed"; fontname="Helvetica";
       params [label="Parameters\ngains.<joint>.p / .d"];
       pid [label="pid_controller\nin ros2_control", fillcolor="#e8f5e9"];
       params -> pid;
     }
     post -> cmd [label="every step, and before the\nfirst one (initial_commands,\npolicy started on activation)"];
     post -> params [label="when the policy\nbecomes active"];
   }

``gains_as_commands``
   The gains travel with the references, as command entries. A switch of policy changes the
   gains in the same step as the references. They are also known before the first step, which
   lets the executor hold the robot (see :doc:`safety`).

``gains_controller``
   The gains are set as parameters of a separate ``pid_controller`` each time the policy
   becomes active. They are sent from a 0.5 s timer, which waits for that controller's
   parameter services; only the latest request is sent, and a rejected parameter is logged,
   not retried. Until they arrive, the new references run with the previous gains.

.. _wrong-encoder-zero:

Joints with a wrong encoder zero
--------------------------------

When the encoder zero of a joint is wrong on one robot, the defaults of the model no longer match
its readings. Two parameters correct them without changing the model, by joint name. Each is the
encoder reading minus the true position (default 0), and they add up:

``joint_position_offset.<joint>``
   A parameter of the host, for the error of the encoder. It applies to every mjlab policy and to
   the :doc:`kinematics <kinematics>`.

``<policy>.default_joint_pos_offset.<joint>``
   For one policy only, on top of the other one: e.g. to tune a policy that leans forward. The
   kinematics ignores it, as it says nothing about where the joint is.

Both stages use their sum, the *offset* below:

- ``joint_pos`` = measured - (default + offset), and the measured positions that start a motion
  ``command`` have the offset removed;
- position reference = scale * action + default (or ``action_offset``) + offset.

The PD law needs no correction: its reference and its measurement have the same error, which
cancels out. Do not correct the measurement as well, that would apply the offset twice.

For example, in the parameters of the host:

.. code-block:: yaml

   policies: [loco_v1741, loco_v1740]
   joint_position_offset: {leg_left_4_joint: 0.0611}  # reads 0.0611 rad too high
   loco_v1740:
     default_joint_pos_offset: {leg_left_4_joint: -0.01}  # this policy only: 0.0511 in total

When a policy is configured, each stage logs a warning for every joint it corrects, with the
default position before and after and both offsets. No such warning for a policy means that it
runs uncorrected. The kinematics logs the offsets it removes too.

An offset that is not finite fails the configuration. So does a ``default_joint_pos_offset`` of a
joint the model does not have, and a ``joint_position_offset`` of a joint that no policy, source or
kinematics uses; one that only some of the policies have is fine.

Everything else still uses the uncorrected reading: the joint limits, TF, any homing motion, the
generic stages, and a plugin that reads ``<joint>/position`` itself, unless it calls
``joint_position_offset()`` (``policy_framework/interfaces/plugin_context.hpp``). Give the homing
motion the offset of the encoder, or the joint jumps when the policy starts.

.. _missing-joints:

Joints the robot does not have
------------------------------

A policy trained on a robot with more joints can run on one without them when those joints can
be held fixed. For example, a Kangaroo policy trained with the pelvis (``pelvis_1_joint``,
``pelvis_2_joint``) runs on a Kangaroo without one, with the pelvis held at zero::

   sources: [cmd_vel, fixed_pelvis]
   fixed_pelvis:
     type: policy_framework/ConstantSource
     entries: [pelvis_1_joint/position, pelvis_1_joint/velocity,
               pelvis_2_joint/position, pelvis_2_joint/velocity]
     values: [0.0, 0.0, 0.0, 0.0]
   loco:
     postprocessor: policy_framework_mjlab/MjlabPostprocessor
     uncommanded_joints: [pelvis_1_joint, pelvis_2_joint]

Both halves are needed:

The state the policy observes
   ``ConstantSource`` writes the fixed values on every cycle, stamped now, so they are never
   stale. Like any input source, its entries are not claimed as state interfaces by the
   controller, so the missing joints are never asked of the robot.

The commands the policy produces
   The policy still outputs an action for each of these joints, as in training (its
   ``actions`` observation keeps them), but ``uncommanded_joints`` makes the postprocessor
   ignore it: no ``<joint>/position``, ``<joint>/velocity``, stiffness or damping entries,
   and no ``gains_controller`` parameters. With no command entry, no executor claims or sends
   anything for these joints, in the node or the controller. Each one must be a joint the
   policy drives, so a typo fails the configuration.

A joint fed by ``ConstantSource`` but left out of ``uncommanded_joints`` also fails the
configuration: ``PdEffortExecutor`` needs real feedback for its PD law and refuses a joint
whose state an input source provides, instead of driving it blind.

The Kangaroo example
--------------------

``kangaroo_mjlab.launch.py`` runs walking policies (``loco_<version>``) and motion policies
(``imitation_<version>``), one per version given in ``loco_models`` and ``imitation_models``.
The first loco version is the default policy, active at start unless ``activation_policy`` or
``resume_last_policy`` choose another (:doc:`policies`). After its ``imitation_frames``, an
imitation returns to the policy it interrupted (the loco version that was running).
The policies can be listed in a YAML file passed as ``config`` instead, each naming its
``model`` as ``<task>/<version>``, with any policy name and per-policy settings on top of
``config/kangaroo/policies.yaml``; see ``config/kangaroo/examples``. The models are looked up
as ``<models_dir>/<robot_type>/<task>/<task>_<version>_mjlab``, ``models_dir`` being by default
``models/simple`` of ``pal_rl_policies``. ``robot_type`` (``full_body_4dof``, the default, or
``lower_body``) also selects the impedance configuration
(``config/kangaroo/<robot_type>_impedance.yaml``); without ``loco_models``, ``full_body_4dof``
runs ``loco_v1741`` alone and ``lower_body`` has no default. With
``activate_impedance_controller:=False`` the controllers are loaded and configured, but left
inactive.

It runs in three modes:

.. list-table::
   :header-rows: 1
   :widths: 24 76

   * - ``mode``
     - What runs
   * - ``controller``
     - ``PolicyController``: policy at 50 Hz, ``PdEffortExecutor`` at 1 kHz writing joint
       efforts, gains as commands
   * - ``controller_async``
     - The same with ``async_inference``
   * - ``node``
     - ``policy_node`` publishing references to a ``pid_controller`` that receives the gains
       as parameters

The settings of each kind of policy are written once, in ``config/kangaroo/policies.yaml``, and
shared by the three modes; the launch copies them into one policy per version. Apart from
the host-specific file, the controller modes differ in three ways: the launch sets
``gains_controller`` to empty and ``gains_as_commands`` to true on every policy, loads the
``damp`` fault damping (``config/kangaroo/<robot_type>_fault_damping.yaml``), and loads
the real robot's safety checks (``config/kangaroo/safety.yaml``) unless
``use_sim_time:=true``. Node mode has no safety checks yet. The README
has the commands.
