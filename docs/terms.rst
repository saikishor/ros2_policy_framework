Observation terms
=================

An ``ObservationTerm`` plugin computes one block of the observation. The terms of the
``policy_framework_terms`` package only use the interfaces of ``policy_framework``, so any
preprocessor that loads ``ObservationTerm`` plugins can use them. ``MjlabPreprocessor``
(:doc:`mjlab`) is the one in this repository: the examples below set its
``<policy>.terms.<term>.type``. To write your own term, see :doc:`extending`.

Velocity command
----------------

``policy_framework_terms/TwistCommandTerm`` reads a velocity command from a
``geometry_msgs/Twist`` topic (default ``cmd_vel``). By default it writes linear.x, linear.y and
angular.z. ``components`` picks other Twist components, in order, and
``range.<component>: [min, max]`` clamps a component to its range (e.g. the training range; a
component without one is not clamped, and a range of a component not in ``components`` fails
configuration):

.. code-block:: yaml

   wbc:
     terms:
       ref_base_ang_vel_b:
         type: policy_framework_terms/TwistCommandTerm
         topic: /cmd_vel
         components: [angular.x, angular.y, angular.z]
         range:
           angular.x: [-0.52, 0.52]
           angular.y: [-0.52, 0.52]
           angular.z: [-0.78, 0.78]

Operator value
--------------

``policy_framework_terms/ScalarTerm`` writes one value set by the operator: its ``value``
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
         type: policy_framework_terms/ScalarTerm
         value: 0.0
         topic: /payload_mass

.. code-block:: bash

   ros2 param set <node> loco_payload.terms.payload_mass.value 2.0
   ros2 topic pub --once /payload_mass std_msgs/msg/Float64 "{data: 2.0}"

Position, orientation and pose commands
---------------------------------------

These terms are user commands read from a stamped message, e.g. a goal:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Term (``policy_framework_terms/``)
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
         type: policy_framework_terms/PositionCommandTerm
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
         type: policy_framework_terms/PositionCommandTerm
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
         type: policy_framework_terms/PositionCommandTerm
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

Former names
------------

These terms were in ``policy_framework_mjlab``. Their former names, e.g.
``policy_framework_mjlab/TwistCommandTerm``, still load, so existing configurations keep working.
The C++ headers and classes have no alias: a term derived from one of them has to use
``policy_framework_terms``.
