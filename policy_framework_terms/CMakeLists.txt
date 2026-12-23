cmake_minimum_required(VERSION 3.16)
project(policy_framework_terms)

# ros2_control's warnings-as-errors set (set_compiler_options()), plus stricter checks below.
find_package(ros2_control_cmake REQUIRED)
set_compiler_options()
# Appended to the set above: virtual-interface mistakes in plugins, unsafe casts, signedness and
# uninitialized reads (most of those are only found in optimized builds).
if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Werror=uninitialized -Werror=non-virtual-dtor -Werror=overloaded-virtual
                      -Werror=suggest-override -Werror=implicit-fallthrough -Werror=old-style-cast
                      -Werror=cast-qual -Werror=sign-conversion)
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  add_compile_options(-Werror=duplicated-cond -Werror=duplicated-branches -Werror=logical-op)
endif()

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/twist_command_term.cpp
  src/scalar_term.cpp
  src/position_command_term.cpp
  src/quaternion_command_term.cpp
  src/pose_command_term.cpp
)
# Not linked by ament_auto (fmt exports only CMake targets); its headers use it too.
target_link_libraries(${PROJECT_NAME} fmt::fmt)
pluginlib_export_plugin_description_file(policy_framework plugins.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plugin_names test/test_plugin_names.cpp)
  target_link_libraries(test_plugin_names ${PROJECT_NAME})
  ament_add_gtest(test_twist_command_term test/test_twist_command_term.cpp)
  target_link_libraries(test_twist_command_term ${PROJECT_NAME})
  ament_add_gtest(test_scalar_term test/test_scalar_term.cpp)
  target_link_libraries(test_scalar_term ${PROJECT_NAME})
  ament_add_gtest(test_position_command_term test/test_position_command_term.cpp)
  target_link_libraries(test_position_command_term ${PROJECT_NAME})
  target_compile_definitions(test_position_command_term PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../policy_framework/test/fixtures/urdf/test_robot.urdf")
  ament_add_gtest(test_quaternion_command_term test/test_quaternion_command_term.cpp)
  target_link_libraries(test_quaternion_command_term ${PROJECT_NAME})
  target_compile_definitions(test_quaternion_command_term PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../policy_framework/test/fixtures/urdf/test_robot.urdf")
  ament_add_gtest(test_pose_command_term test/test_pose_command_term.cpp)
  target_link_libraries(test_pose_command_term ${PROJECT_NAME})
  target_compile_definitions(test_pose_command_term PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../policy_framework/test/fixtures/urdf/test_robot.urdf")
endif()

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
