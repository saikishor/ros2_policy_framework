Parameters
==========

Every parameter, generated from the generate_parameter_library definitions (the ``params/``
YAML files of each package), so this page always matches the code. Each section starts with the
defaults as a parameter file, nested where the node reads them: a plugin's parameters are under
its name (``<source>``, ``<executor>``, ``<check>``), a policy's stages and inference under the
policy name (``<policy>``), and ``null`` marks a parameter without a default, which must be set.
The host parameters (``policy_runner``) are the same in ``policy_controller``, whose node is
named after the controller. The parameters declared in code, such as the mjlab observation
terms and extra inputs, are listed at the end of their plugin's section.

Hosts
-----

``policy_controller``
^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/hosts/policy_controller_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/hosts/policy_controller_parameters.yaml
   :node: policy_controller

.. generate_parameter_library_details:: ../policy_framework/params/hosts/policy_controller_parameters.yaml

``policy_node``
^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/hosts/policy_node_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/hosts/policy_node_parameters.yaml
   :node: policy_node

.. generate_parameter_library_details:: ../policy_framework/params/hosts/policy_node_parameters.yaml

``policy_runner``
^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/hosts/policy_runner_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/hosts/policy_runner_parameters.yaml
   :node: policy_node

.. generate_parameter_library_details:: ../policy_framework/params/hosts/policy_runner_parameters.yaml
   parameters_context/policy_runner.yaml

Core
----

``kinematics``
^^^^^^^^^^^^^^

Defined in ``policy_framework/params/core/kinematics_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/core/kinematics_parameters.yaml
   :node: policy_node
   :prefix: kinematics

.. generate_parameter_library_details:: ../policy_framework/params/core/kinematics_parameters.yaml

Input sources
-------------

``constant_source``
^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/sources/constant_source_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/sources/constant_source_parameters.yaml
   :node: policy_node
   :prefix: <source>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/sources/constant_source_parameters.yaml

``imu_source``
^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/sources/imu_source_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/sources/imu_source_parameters.yaml
   :node: policy_node
   :prefix: <source>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/sources/imu_source_parameters.yaml

``joint_state_source``
^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/sources/joint_state_source_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/sources/joint_state_source_parameters.yaml
   :node: policy_node
   :prefix: <source>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/sources/joint_state_source_parameters.yaml

``topic_parameters``
^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/sources/topic_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/sources/topic_parameters.yaml
   :node: policy_node
   :prefix: <source>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/sources/topic_parameters.yaml

``twist_source``
^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/sources/twist_source_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/sources/twist_source_parameters.yaml
   :node: policy_node
   :prefix: <source>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/sources/twist_source_parameters.yaml

Stages
------

``concat_preprocessor``
^^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/stages/concat_preprocessor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/stages/concat_preprocessor_parameters.yaml
   :node: policy_node
   :prefix: <policy>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/stages/concat_preprocessor_parameters.yaml

``split_postprocessor``
^^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/stages/split_postprocessor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/stages/split_postprocessor_parameters.yaml
   :node: policy_node
   :prefix: <policy>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/stages/split_postprocessor_parameters.yaml

Inference
---------

``onnx_inference``
^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/inference/onnx_inference_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/inference/onnx_inference_parameters.yaml
   :node: policy_node
   :prefix: <policy>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/inference/onnx_inference_parameters.yaml

Executors
---------

``multi_dof_command_executor``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/executors/multi_dof_command_executor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/executors/multi_dof_command_executor_parameters.yaml
   :node: policy_node
   :prefix: <executor>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/executors/multi_dof_command_executor_parameters.yaml

``pd_effort_executor``
^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/executors/pd_effort_executor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/executors/pd_effort_executor_parameters.yaml
   :node: policy_node
   :prefix: <executor>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/executors/pd_effort_executor_parameters.yaml
   parameters_context/pd_effort_executor.yaml

``reference_interface_executor``
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/executors/reference_interface_executor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/executors/reference_interface_executor_parameters.yaml
   :node: policy_node
   :prefix: <executor>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/executors/reference_interface_executor_parameters.yaml

Safety checks
-------------

``encoder_mismatch_check``
^^^^^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/safety/encoder_mismatch_check_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/safety/encoder_mismatch_check_parameters.yaml
   :node: policy_node
   :prefix: <check>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/safety/encoder_mismatch_check_parameters.yaml

``jump_check``
^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/safety/jump_check_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/safety/jump_check_parameters.yaml
   :node: policy_node
   :prefix: <check>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/safety/jump_check_parameters.yaml

``mock_safety_check``
^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/safety/mock_safety_check_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/safety/mock_safety_check_parameters.yaml
   :node: policy_node
   :prefix: <check>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/safety/mock_safety_check_parameters.yaml

``state_bounds_check``
^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/safety/state_bounds_check_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/safety/state_bounds_check_parameters.yaml
   :node: policy_node
   :prefix: <check>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/safety/state_bounds_check_parameters.yaml

``state_value_check``
^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework/params/plugins/safety/state_value_check_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework/params/plugins/safety/state_value_check_parameters.yaml
   :node: policy_node
   :prefix: <check>

.. generate_parameter_library_details:: ../policy_framework/params/plugins/safety/state_value_check_parameters.yaml

mjlab
-----

``mjlab_postprocessor``
^^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework_mjlab/params/mjlab_postprocessor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework_mjlab/params/mjlab_postprocessor_parameters.yaml
   :node: policy_node
   :prefix: <policy>

.. generate_parameter_library_details:: ../policy_framework_mjlab/params/mjlab_postprocessor_parameters.yaml
   parameters_context/mjlab_postprocessor.yaml

``mjlab_preprocessor``
^^^^^^^^^^^^^^^^^^^^^^

Defined in ``policy_framework_mjlab/params/mjlab_preprocessor_parameters.yaml``.

.. generate_parameter_library_default:: ../policy_framework_mjlab/params/mjlab_preprocessor_parameters.yaml
   :node: policy_node
   :prefix: <policy>

.. generate_parameter_library_details:: ../policy_framework_mjlab/params/mjlab_preprocessor_parameters.yaml
   parameters_context/mjlab_preprocessor.yaml
