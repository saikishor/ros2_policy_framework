Kinematics
==========

Some observation terms need to know where the links of the robot are: the orientation of the
pelvis when the IMU sits on the torso, or the position of a hand. Instead of every term
loading the robot description and tracking the joints on its own, the framework offers one
shared model.

.. code-block:: yaml

   kinematics:
     enabled: true
     joints: []           # empty: every movable joint not in excluded_joints
     excluded_joints: []  # joints locked at zero; not with joints
     use_mimic: false     # true: mimic joints follow their joint

What it is
----------

``Kinematics`` is a `Pinocchio <https://github.com/stack-of-tasks/pinocchio>`_ model of the
whole robot, built from the robot description (URDF). Given the joint positions and
velocities it computes, for every link:

- its pose relative to the root link of the URDF, or relative to any other link;
- its velocity.

The model has a *fixed base*: it knows how the links are placed relative to each other, not
where the robot is in the world. The world is brought in by the IMU: two helpers combine an
IMU measurement with the model to answer *what would this IMU measure if it were mounted on
that other link?*

.. graphviz::

   digraph base_from_imu {
     rankdir=LR;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     imu [label="IMU on the torso\norientation, angular velocity"];
     joints [label="Joint positions\nand velocities"];
     model [label="Kinematics\ntorso relative to pelvis", fillcolor="#fff6d9"];
     base [label="Pelvis in the world\norientation, angular velocity", fillcolor="#e8f5e9"];
     joints -> model;
     imu -> base;
     model -> base;
   }

``world_orientation(frame, imu_frame, imu_orientation)``
   The orientation of a link in the world.

``world_angular_velocity(frame, imu_frame, gyroscope)``
   The angular velocity of a link relative to the world, expressed in the link's own axes,
   with the motion of the joints between the IMU and that link accounted for.

``frame`` and ``imu_frame`` are indices returned by ``frame(link)``, looked up once while
configuring.

Who feeds it
------------

When enabled, the joints of the model are registered as state entries
(``<joint>/position`` and ``<joint>/velocity``), so the controller claims those that no input
source provides as state interfaces and the node expects them from an input source. The host updates the model from
those entries: the controller on every update, the node on every tick, once every joint
position and velocity has been received.

A joint whose encoder zero is wrong is corrected with the host parameter
``joint_position_offset.<joint>``: it is removed from the position given to the model, in both
models of `One model or two`_ and for the mimic joints that follow the joint
(:ref:`wrong-encoder-zero`).

If only some joints have a state, either list them in ``joints`` or list the others in
``excluded_joints``, whichever is shorter; set one, not both. Joints left out are locked at
zero: the links past them are placed as if the joint were at zero, so only exclude joints
whose links no policy reads, or that really stay at zero.

URDF mimic joints (a second gripper finger, for example) are ordinary joints by default, so
the model waits for their own position and velocity. With ``use_mimic: true`` they follow the
joint they mimic (``multiplier * joint + offset``) and need no state. A mimic joint is then
locked together with its joint, at its offset, and cannot be listed in ``joints``: list the
joint it mimics instead. A mimic of a mimic joint is refused.

Who reads it
------------

Policy plugins receive the model in their configuration context (``ctx.kinematics``). They
look up the links they need once, while configuring, and read poses during the cycle.
``PositionCommandTerm``, ``QuaternionCommandTerm`` and ``PoseCommandTerm`` (:doc:`mjlab`) use it
to transform a goal to the frame of the policy, and to hold a link where it was when there is no
goal.
``SafetyCheck`` plugins receive the host model the same way; input sources and executors get
none.

Other code can read it too, through ``PolicyController::kinematics()``. Reading and updating
are protected by a real-time mutex: the update never waits (if a reader holds the lock, that
one update is skipped and the next one catches up), and a reader only holds the lock for the
time of a copy.

One model or two
----------------

A policy step must read frames that belong to the joint state it is reading. When the step
runs in the control loop that is automatic. With ``async_inference`` the step runs in
another thread on a snapshot of the state, while the control loop moves on. The framework
then keeps two models:

.. graphviz::

   digraph two_models {
     rankdir=LR;
     node [shape=box, style="rounded,filled", fillcolor="#eef3fb", fontname="Helvetica", fontsize=11];
     edge [fontname="Helvetica", fontsize=10];
     subgraph cluster_rt {
       label="Control loop"; style="rounded,dashed"; fontname="Helvetica";
       live [label="Live state\n(every update)", shape=cylinder, fillcolor="#fff6d9"];
       host_model [label="Host model\nPolicyController::kinematics()"];
       live -> host_model;
     }
     subgraph cluster_thread {
       label="Inference thread"; style="rounded,dashed"; fontname="Helvetica";
       snap [label="State snapshot\n(per policy step)", shape=cylinder, fillcolor="#fff6d9"];
       policy_model [label="Policy model\nctx.kinematics"];
       terms [label="Observation terms", fillcolor="#e8f5e9"];
       snap -> policy_model -> terms;
       snap -> terms;
     }
     live -> snap [label="copied at the\npolicy tick"];
     host_model -> checks [label="read by"];
     host_model -> others [label="read by"];
     checks [label="Safety checks", fillcolor="#fde8e8"];
     others [label="Other code", shape=plaintext, fillcolor=none];
   }

A term therefore never has to think about threads: the model it was given always matches the
state it is given.

Current limitations
-------------------

- No position or linear velocity of the base in the world. That needs a state estimator.
- Joints must be revolute, continuous or prismatic. Lock the others by adding them to
  ``excluded_joints`` (or by leaving them out of ``joints``).
- A mimic joint cannot mimic another mimic joint (with ``use_mimic: true``).

Why mimic joints are not Pinocchio mimic joints
-----------------------------------------------

Pinocchio can model mimic joints itself (``buildModelFromXML(..., mimic = true)``): a mimic
joint then has no coordinates of its own and reads those of the joint it mimics. That was the
first implementation of ``use_mimic``, and it was dropped because of a limit of Pinocchio 4.0:
its URDF parser refuses a mimic joint added before the joint it mimics, with *The parent joint
of the mimic joint is not in the kinematic tree*, and sibling joints appear to be added in name
order, not in the order of the file (renaming a mimic joint so that it sorts first is enough to
trigger it). A gripper whose ``left_finger_joint`` mimics its ``right_finger_joint`` could not
be loaded.

Instead, Pinocchio parses mimic joints as ordinary joints, and ``Kinematics`` reads the mimic
tags from the URDF (urdfdom) and sets each mimic joint from its joint on every update. When the
parser accepts mimic joints in any order, the Pinocchio mimic joints can replace this. Two
things to keep then: ``buildReducedModel`` needs a mimic joint locked together with its joint
(it looks the joint up in the reduced model), and a mimic joint has ``nq = nv = 0``, so it must
be skipped by the joint type check. The test
``Kinematics.MimicJointNamedBeforeItsJointFollowsIt`` checks the ordering case.
