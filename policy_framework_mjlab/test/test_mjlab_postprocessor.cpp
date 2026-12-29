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

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "policy_framework_mjlab/mjlab_postprocessor.hpp"
#include "rclcpp/rclcpp.hpp"

using policy_framework::DataStore;
using policy_framework::ModelInfo;
using policy_framework::PluginContext;
using policy_framework_mjlab::MjlabPostprocessor;
using StringArray = std::vector<std::string>;

namespace
{

// 3 joints, the middle one passive (not actuated by the policy).
ModelInfo model()
{
  ModelInfo m;
  m.metadata = {
    {"joint_names", "a,passive,c"}, {"default_joint_pos", "0.1,0.2,0.3"},
    {"action_scale", "2.0,3.0"},    {"joint_stiffness", "10.0,30.0"},
    {"joint_damping", "1.0,3.0"},
  };
  m.outputs["actions"] = {{1, 2}, {0.0F, 0.0F}};
  return m;
}

PluginContext make_context(std::vector<rclcpp::Parameter> params)
{
  params.push_back({"p.excluded_joints", StringArray{"passive"}});
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  return {std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mjlab_post", opts), "p"};
}

}  // namespace

TEST(MjlabPostprocessor, ScalesAndOffsetsActionsOfActuatedJoints)
{
  const auto m = model();
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(make_context({}), m, commands);
  EXPECT_EQ(
    commands.names(), (StringArray{"a/position", "a/velocity", "c/position", "c/velocity"}));

  auto out = m.outputs;
  out["actions"].data = {1.0F, -1.0F};
  ASSERT_TRUE(post.compute(out, 7.5, commands));
  EXPECT_NEAR(commands.get(commands.index("a/position")), 2.0 * 1.0 + 0.1, 1e-6);
  // Commands carry the stamp of the observation they were computed from.
  EXPECT_DOUBLE_EQ(commands.stamp(commands.index("a/position")), 7.5);
  EXPECT_DOUBLE_EQ(commands.stamp(commands.index("c/velocity")), 7.5);
  EXPECT_NEAR(commands.get(commands.index("c/position")), 3.0 * -1.0 + 0.3, 1e-6);
  EXPECT_TRUE(commands.received(commands.index("c/velocity")));
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/velocity")), 0.0);
}

TEST(MjlabPostprocessor, PalExportsNameTheirActionJointsAndOffsets)
{
  auto m = model();
  m.metadata["action_joint_names"] = "c,a";  // their own order; 'passive' needs no exclusion
  m.metadata["action_offset"] = "1.0,2.0";
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(make_context({{"p.velocity_interface", ""}}), m, commands);
  EXPECT_EQ(commands.names(), (StringArray{"c/position", "a/position"}));
  auto out = m.outputs;
  out["actions"].data = {0.5F, -1.0F};
  ASSERT_TRUE(post.compute(out, 0.0, commands));
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/position")), 2.0 * 0.5 + 1.0);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("a/position")), 3.0 * -1.0 + 2.0);

  // Without action_offset the offsets are the default positions of the action joints.
  m.metadata.erase("action_offset");
  DataStore other;
  MjlabPostprocessor post2;
  post2.configure(make_context({{"p.velocity_interface", ""}}), m, other);
  ASSERT_TRUE(post2.compute(out, 0.0, other));
  EXPECT_DOUBLE_EQ(other.get(other.index("c/position")), 2.0 * 0.5 + 0.3);
}

TEST(MjlabPostprocessor, DefaultJointPosOffsetShiftsTheCommands)
{
  const std::vector<rclcpp::Parameter> offset{{"p.default_joint_pos_offset.c", 0.0611}};
  auto m = model();
  const auto out = m.outputs;  // zero actions: the commands are the defaults
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(make_context(offset), m, commands);
  ASSERT_TRUE(post.compute(out, 0.0, commands));
  EXPECT_DOUBLE_EQ(commands.get(commands.index("a/position")), 0.1);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/position")), 0.3 + 0.0611);

  // Also on top of the action_offset of pal_mjlab exports, by name: their order differs.
  m.metadata["action_joint_names"] = "c,a";
  m.metadata["action_offset"] = "1.0,2.0";
  DataStore other;
  MjlabPostprocessor post2;
  post2.configure(make_context(offset), m, other);
  ASSERT_TRUE(post2.compute(out, 0.0, other));
  EXPECT_DOUBLE_EQ(other.get(other.index("c/position")), 1.0 + 0.0611);
  EXPECT_DOUBLE_EQ(other.get(other.index("a/position")), 2.0);
}

TEST(MjlabPostprocessor, TheOffsetOfTheRobotAddsToTheOneOfThePolicy)
{
  const auto m = model();  // zero actions: the commands are the defaults
  DataStore commands;
  MjlabPostprocessor post;
  // `other`: a joint of the robot that this model does not have.
  post.configure(
    make_context(
      {{"joint_position_offset.a", 0.05},
       {"joint_position_offset.c", 0.05},
       {"joint_position_offset.other", 0.05},
       {"p.default_joint_pos_offset.c", -0.02}}),
    m, commands);
  ASSERT_TRUE(post.compute(m.outputs, 0.0, commands));
  EXPECT_NEAR(commands.get(commands.index("a/position")), 0.1 + 0.05, 1e-9);
  EXPECT_NEAR(commands.get(commands.index("c/position")), 0.3 + 0.05 - 0.02, 1e-9);
}

TEST(MjlabPostprocessor, RejectsAnInvalidDefaultJointPosOffset)
{
  for (const auto & bad :
       {rclcpp::Parameter("p.default_joint_pos_offset.typo", 0.1),
        rclcpp::Parameter("p.default_joint_pos_offset.a", std::nan(""))})
  {
    DataStore commands;
    MjlabPostprocessor post;
    EXPECT_THROW(post.configure(make_context({bad}), model(), commands), std::runtime_error)
      << bad.get_name();
  }
}

TEST(MjlabPostprocessor, GainsCanBeWrittenAsCommandsForAControllerSidePdLaw)
{
  const auto m = model();
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(make_context({{"p.gains_as_commands", true}}), m, commands);
  for (const auto * n : {"a/stiffness", "a/damping", "c/stiffness", "c/damping"})
  {
    EXPECT_TRUE(commands.find(n).has_value()) << n;
  }
  // Before the first step only the gains are known, for the executors to hold the robot.
  post.initial_commands(commands);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/stiffness")), 30.0);
  EXPECT_TRUE(commands.received(commands.index("a/damping")));
  EXPECT_FALSE(commands.received(commands.index("a/position")));

  auto out = m.outputs;
  ASSERT_TRUE(post.compute(out, 7.5, commands));
  EXPECT_DOUBLE_EQ(commands.get(commands.index("a/stiffness")), 10.0);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/stiffness")), 30.0);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/damping")), 3.0);
  EXPECT_DOUBLE_EQ(commands.stamp(commands.index("a/damping")), 7.5);

  // A PD law cannot run without gains: missing metadata gains are a configuration error.
  auto no_gains = model();
  no_gains.metadata.erase("joint_stiffness");
  DataStore other;
  MjlabPostprocessor post2;
  EXPECT_THROW(
    post2.configure(make_context({{"p.gains_as_commands", true}}), no_gains, other),
    std::runtime_error);
}

TEST(MjlabPostprocessor, RejectsInvalidParameters)
{
  DataStore commands;
  MjlabPostprocessor post;
  EXPECT_ANY_THROW(post.configure(make_context({{"p.position_interface", ""}}), model(), commands));
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({{"p.excluded_joints", StringArray{"passive", "passive"}}});
  DataStore other;
  MjlabPostprocessor post2;
  EXPECT_ANY_THROW(post2.configure(
    {std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mjlab_post_dup", opts), "p"}, model(),
    other));
}

TEST(MjlabPostprocessor, VelocityReferenceCanBeDisabled)
{
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(make_context({{"p.velocity_interface", ""}}), model(), commands);
  EXPECT_EQ(commands.names(), (StringArray{"a/position", "c/position"}));
}

TEST(MjlabPostprocessor, RejectsActionCountMismatch)
{
  rclcpp::NodeOptions opts;  // no excluded joints: 3 joints for 2 actions
  const PluginContext ctx{
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_mjlab_post_bad", opts), "p"};
  DataStore commands;
  MjlabPostprocessor post;
  EXPECT_THROW(post.configure(ctx, model(), commands), std::runtime_error);
}

TEST(MjlabPostprocessor, RejectsDefaultsNotMatchingTheJoints)
{
  auto m = model();
  m.metadata["default_joint_pos"] = "0.1,0.2,0.3,0.4";  // one more than joint_names
  DataStore commands;
  MjlabPostprocessor post;
  EXPECT_THROW(post.configure(make_context({}), m, commands), std::runtime_error);
}

TEST(MakeGainParameters, NamesPidGainsPerJoint)
{
  const auto params =
    policy_framework_mjlab::make_gain_parameters({"a", "c"}, {10.0, 30.0}, {1.0, 3.0});
  ASSERT_EQ(params.size(), 4u);
  EXPECT_EQ(params[0].get_name(), "gains.a.p");
  EXPECT_DOUBLE_EQ(params[0].as_double(), 10.0);
  EXPECT_EQ(params[3].get_name(), "gains.c.d");
  EXPECT_DOUBLE_EQ(params[3].as_double(), 3.0);
  EXPECT_THROW(
    policy_framework_mjlab::make_gain_parameters({"a", "c"}, {10.0}, {1.0, 3.0}),
    std::invalid_argument);
}

TEST(MjlabPostprocessor, SendsPolicyGainsToTheControllerOnReset)
{
  auto pid = std::make_shared<rclcpp::Node>("fake_pid");
  for (const auto * n : {"gains.a.p", "gains.a.d", "gains.c.p", "gains.c.d"})
  {
    pid->declare_parameter<double>(n, 0.0);
  }
  DataStore commands;
  MjlabPostprocessor post;
  const auto ctx = make_context({{"p.gains_controller", "/fake_pid"}});
  post.configure(ctx, model(), commands);
  post.activate();

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(pid);
  exec.add_node(ctx.node->get_node_base_interface());
  for (int i = 0; i < 300 && pid->get_parameter("gains.c.d").as_double() < 1.0; ++i)
  {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_DOUBLE_EQ(pid->get_parameter("gains.a.p").as_double(), 10.0);
  EXPECT_DOUBLE_EQ(pid->get_parameter("gains.c.d").as_double(), 3.0);
}

TEST(MjlabPostprocessor, OnlyTheLatestActivatedPolicyGainsAreSent)
{
  auto pid = std::make_shared<rclcpp::Node>("fake_pid_latest");
  for (const auto * n : {"gains.a.p", "gains.a.d", "gains.c.p", "gains.c.d"})
  {
    pid->declare_parameter<double>(n, 0.0);
  }
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(
    {{"walk.excluded_joints", StringArray{"passive"}},
     {"walk.gains_controller", "/fake_pid_latest"},
     {"jump.excluded_joints", StringArray{"passive"}},
     {"jump.gains_controller", "/fake_pid_latest"}});
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_latest_gains", opts);
  auto jump_model = model();
  jump_model.metadata["joint_stiffness"] = "99.0,99.0";
  DataStore commands;
  MjlabPostprocessor walk, jump;
  walk.configure({node, "walk"}, model(), commands);
  jump.configure({node, "jump"}, jump_model, commands);

  // Two activations within one gains period: jump, then walk. walk was configured first, so
  // its timer fires first: without latest-wins, jump's gains would land last.
  jump.activate();
  walk.activate();

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(pid);
  exec.add_node(node->get_node_base_interface());
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
  while (std::chrono::steady_clock::now() < end)
  {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_DOUBLE_EQ(pid->get_parameter("gains.a.p").as_double(), 10.0);
}

TEST(MjlabPostprocessor, UncommandedJointsKeepTheirActionButGetNoCommands)
{
  // E.g. a policy trained with a pelvis, run on a robot without one: the policy still outputs
  // the pelvis action, but nothing may be sent to the missing joint.
  const auto m = model();
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(
    make_context({{"p.uncommanded_joints", StringArray{"a"}}, {"p.gains_as_commands", true}}), m,
    commands);
  EXPECT_EQ(
    commands.names(), (StringArray{"c/position", "c/velocity", "c/stiffness", "c/damping"}));

  auto out = m.outputs;
  out["actions"].data = {1.0F, -1.0F};
  ASSERT_TRUE(post.compute(out, 0.0, commands));
  // c keeps its own action, scale and offset: the second ones.
  EXPECT_NEAR(commands.get(commands.index("c/position")), 3.0 * -1.0 + 0.3, 1e-6);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/stiffness")), 30.0);
}

TEST(MjlabPostprocessor, UncommandedJointsMustBeNonExcludedJoints)
{
  DataStore commands;
  MjlabPostprocessor post;
  // 'passive' is excluded, 'typo' does not exist.
  for (const auto & j : {"passive", "typo"})
  {
    EXPECT_THROW(
      post.configure(make_context({{"p.uncommanded_joints", StringArray{j}}}), model(), commands),
      std::runtime_error)
      << j;
  }
}

TEST(MjlabPostprocessor, UncommandedJointsGetNoControllerGains)
{
  // The controller has no gains for the uncommanded joint. This fake accepts any parameter, so
  // that gains sent for it show up.
  auto pid = std::make_shared<rclcpp::Node>(
    "fake_pid_uncommanded", rclcpp::NodeOptions().allow_undeclared_parameters(true));
  for (const auto * n : {"gains.c.p", "gains.c.d"})
  {
    pid->declare_parameter<double>(n, 0.0);
  }
  DataStore commands;
  MjlabPostprocessor post;
  const auto ctx = make_context(
    {{"p.gains_controller", "/fake_pid_uncommanded"}, {"p.uncommanded_joints", StringArray{"a"}}});
  post.configure(ctx, model(), commands);
  post.activate();

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(pid);
  exec.add_node(ctx.node->get_node_base_interface());
  for (int i = 0; i < 300 && pid->get_parameter("gains.c.d").as_double() < 1.0; ++i)
  {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_DOUBLE_EQ(pid->get_parameter("gains.c.p").as_double(), 30.0);
  EXPECT_DOUBLE_EQ(pid->get_parameter("gains.c.d").as_double(), 3.0);
  EXPECT_FALSE(pid->has_parameter("gains.a.p"));
  EXPECT_FALSE(pid->has_parameter("gains.a.d"));
}

namespace
{

// As model(), plus a joint 'u' with gains (actuated in training) but no action.
ModelInfo model_with_actionless_joint()
{
  ModelInfo m = model();
  m.metadata["joint_names"] = "a,passive,u,c";
  m.metadata["default_joint_pos"] = "0.1,0.2,0.25,0.3";
  m.metadata["joint_stiffness"] = "10.0,20.0,30.0";
  m.metadata["joint_damping"] = "1.0,2.0,3.0";
  return m;
}

}  // namespace

TEST(MjlabPostprocessor, UncommandedJointsMayHaveNoAction)
{
  // E.g. a legs-only policy that observes the arms, trained with the arms held by their PD:
  // the metadata gains include the arms, the actions do not, and nothing may claim the arms.
  // The action count tells it apart from an uncommanded joint that has an action.
  const auto m = model_with_actionless_joint();
  DataStore commands;
  MjlabPostprocessor post;
  post.configure(
    make_context({{"p.uncommanded_joints", StringArray{"u"}}, {"p.gains_as_commands", true}}), m,
    commands);
  EXPECT_EQ(
    commands.names(), (StringArray{
                        "a/position", "a/velocity", "c/position", "c/velocity", "a/stiffness",
                        "a/damping", "c/stiffness", "c/damping"}));

  auto out = m.outputs;
  out["actions"].data = {1.0F, -1.0F};
  ASSERT_TRUE(post.compute(out, 0.0, commands));
  EXPECT_NEAR(commands.get(commands.index("a/position")), 2.0 * 1.0 + 0.1, 1e-6);
  EXPECT_NEAR(commands.get(commands.index("c/position")), 3.0 * -1.0 + 0.3, 1e-6);
  // c gets its own gains, the ones after u's.
  EXPECT_DOUBLE_EQ(commands.get(commands.index("a/stiffness")), 10.0);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/stiffness")), 30.0);
  EXPECT_DOUBLE_EQ(commands.get(commands.index("c/damping")), 3.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
