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

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "policy_framework/plugins/executors/interface_executors.hpp"
#include "rclcpp/rclcpp.hpp"

using policy_framework::DataStore;
using policy_framework::FaultReaction;
using policy_framework::PdEffortExecutor;
using policy_framework::PluginContext;
using StringArray = std::vector<std::string>;
using Doubles = std::vector<double>;

namespace
{

PluginContext make_context(const std::vector<rclcpp::Parameter> & params)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  return {
    std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_interface_executors", opts), "pd"};
}

void set(DataStore & s, const std::string & name, double v) { s.set(s.index(name), v, 1.0); }

class PdEffortExecutorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    for (const auto * n : {"a/position", "a/velocity", "b/position", "b/velocity"})
    {
      commands.add(n);
    }
  }

  void configure(const std::vector<rclcpp::Parameter> & params)
  {
    pd.configure(make_context(params), commands, state);
    values.assign(pd.command_interfaces().size(), 0.0);
  }

  /// Robot at q = (1, 2), dq = (0.5, -1); references q = (1.5, 1), dq = (0, 0).
  void set_robot_and_references()
  {
    set(state, "a/position", 1.0);
    set(state, "a/velocity", 0.5);
    set(state, "b/position", 2.0);
    set(state, "b/velocity", -1.0);
    set(commands, "a/position", 1.5);
    set(commands, "a/velocity", 0.0);
    set(commands, "b/position", 1.0);
    set(commands, "b/velocity", 0.0);
  }

  DataStore commands;
  DataStore state;
  PdEffortExecutor pd;
  Doubles values;
};

}  // namespace

TEST_F(PdEffortExecutorTest, ClaimsEffortOfEveryPositionCommandAndReadsJointStates)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  EXPECT_EQ(pd.command_interfaces(), (StringArray{"a/effort", "b/effort"}));
  for (const auto * n : {"a/position", "a/velocity", "b/position", "b/velocity"})
  {
    EXPECT_TRUE(state.find(n).has_value()) << n;
  }
}

TEST_F(PdEffortExecutorTest, ComputesPdEffortWithParameterGains)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  set_robot_and_references();
  pd.write(commands, state, values);
  EXPECT_DOUBLE_EQ(values[0], 10.0 * (1.5 - 1.0) + 1.0 * (0.0 - 0.5));
  EXPECT_DOUBLE_EQ(values[1], 20.0 * (1.0 - 2.0) + 2.0 * (0.0 + 1.0));
}

TEST_F(PdEffortExecutorTest, GainsWrittenByThePolicyOverrideTheParameters)
{
  for (const auto * n : {"a/stiffness", "a/damping", "b/stiffness", "b/damping"})
  {
    commands.add(n);
  }
  configure({});  // no parameter gains needed when the policy writes them
  set_robot_and_references();
  set(commands, "a/stiffness", 4.0);
  set(commands, "a/damping", 0.5);
  set(commands, "b/stiffness", 8.0);
  set(commands, "b/damping", 1.0);
  pd.write(commands, state, values);
  EXPECT_DOUBLE_EQ(values[0], 4.0 * 0.5 + 0.5 * -0.5);
  EXPECT_DOUBLE_EQ(values[1], 8.0 * -1.0 + 1.0 * 1.0);
}

TEST_F(PdEffortExecutorTest, ClampsToTheEffortLimits)
{
  configure(
    {{"pd.stiffness", Doubles{100.0, 100.0}},
     {"pd.damping", Doubles{0.0, 0.0}},
     {"pd.effort_limits.a", 10.0},
     {"pd.effort_limits.b", 30.0}});
  set_robot_and_references();
  pd.write(commands, state, values);
  EXPECT_DOUBLE_EQ(values[0], 10.0);   // 50 clamped
  EXPECT_DOUBLE_EQ(values[1], -30.0);  // -100 clamped
}

TEST_F(PdEffortExecutorTest, WritesNothingForAJointWithMissingOrInvalidData)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  pd.write(commands, state, values);  // nothing received yet
  EXPECT_TRUE(std::isnan(values[0]));
  EXPECT_TRUE(std::isnan(values[1]));

  set_robot_and_references();
  set(state, "b/position", std::numeric_limits<double>::quiet_NaN());
  pd.write(commands, state, values);
  EXPECT_FALSE(std::isnan(values[0]));
  EXPECT_TRUE(std::isnan(values[1]));
}

TEST_F(PdEffortExecutorTest, HoldKeepsThePositionOfItsStart)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  set_robot_and_references();  // the references are not used: the policy has not run yet
  pd.write_initial(commands, state, values, true);
  EXPECT_DOUBLE_EQ(values[0], -1.0 * 0.5);
  EXPECT_DOUBLE_EQ(values[1], -2.0 * -1.0);

  set(state, "a/position", 1.2);
  set(state, "a/velocity", 0.0);
  pd.write_initial(commands, state, values, false);
  EXPECT_DOUBLE_EQ(values[0], 10.0 * (1.0 - 1.2));

  // A new start holds the position of that moment.
  pd.write_initial(commands, state, values, true);
  EXPECT_DOUBLE_EQ(values[0], 0.0);
}

TEST_F(PdEffortExecutorTest, HoldWithoutAStartKeepsThePositionOfTheFirstCall)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  set_robot_and_references();
  // Not towards position 0: nothing was held yet.
  pd.write_initial(commands, state, values, false);
  EXPECT_DOUBLE_EQ(values[0], -1.0 * 0.5);
  EXPECT_DOUBLE_EQ(values[1], -2.0 * -1.0);
}

TEST_F(PdEffortExecutorTest, HoldUsesTheGainsWrittenByThePolicyAndNothingWithoutGains)
{
  for (const auto * n : {"a/stiffness", "a/damping", "b/stiffness", "b/damping"})
  {
    commands.add(n);
  }
  configure({});
  set_robot_and_references();
  pd.write_initial(commands, state, values, true);
  EXPECT_TRUE(std::isnan(values[0]));  // no gains yet: leave the interface unchanged

  set(commands, "a/stiffness", 100.0);
  set(commands, "a/damping", 4.0);
  set(state, "a/position", 0.9);
  pd.write_initial(commands, state, values, false);
  EXPECT_DOUBLE_EQ(values[0], 100.0 * (1.0 - 0.9) - 4.0 * 0.5);
  EXPECT_TRUE(std::isnan(values[1]));
}

TEST_F(PdEffortExecutorTest, SafeValuesAreZeroEffort)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  values.assign(2, 7.0);
  pd.safe_values(values);
  EXPECT_EQ(values, (Doubles{0.0, 0.0}));
}

TEST_F(PdEffortExecutorTest, FaultDampIsTheFaultDampingAgainstTheVelocityWithinTheLimits)
{
  configure(
    {{"pd.stiffness", Doubles{10.0, 10.0}},
     {"pd.damping", Doubles{1.0, 1.0}},
     {"pd.fault_damping.a", 4.0},
     {"pd.fault_damping.b", 2.0},
     {"pd.effort_limits.a", 1.0}});
  set_robot_and_references();
  pd.fault(commands, state, values, FaultReaction::DAMP, true);
  EXPECT_DOUBLE_EQ(values[0], -1.0);  // -4 * 0.5, clamped
  EXPECT_DOUBLE_EQ(values[1], 2.0);   // -2 * -1
  set(state, "b/velocity", std::nan(""));
  pd.fault(commands, state, values, FaultReaction::DAMP, false);
  EXPECT_DOUBLE_EQ(values[1], 0.0);  // no valid velocity: no effort
}

TEST_F(PdEffortExecutorTest, FaultHoldKeepsThePoseOfTheFault)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  set_robot_and_references();  // the references are not followed after a fault
  pd.fault(commands, state, values, FaultReaction::HOLD, true);
  EXPECT_DOUBLE_EQ(values[0], -1.0 * 0.5);
  set(state, "a/position", 1.2);
  set(state, "a/velocity", 0.0);
  pd.fault(commands, state, values, FaultReaction::HOLD, false);
  EXPECT_DOUBLE_EQ(values[0], 10.0 * (1.0 - 1.2));
}

TEST_F(PdEffortExecutorTest, FaultHoldIsZeroEffortForAJointWithoutGains)
{
  for (const auto * n : {"a/stiffness", "a/damping", "b/stiffness", "b/damping"})
  {
    commands.add(n);
  }
  configure({});
  set_robot_and_references();
  pd.fault(commands, state, values, FaultReaction::HOLD, true);
  // Not left unchanged like write_initial() would: the last effort of the policy must not stay
  // applied.
  EXPECT_EQ(values, (Doubles{0.0, 0.0}));
}

TEST_F(PdEffortExecutorTest, FaultSafeIsZeroEffort)
{
  configure({{"pd.stiffness", Doubles{10.0, 20.0}}, {"pd.damping", Doubles{1.0, 2.0}}});
  set_robot_and_references();
  values.assign(2, 7.0);
  pd.fault(commands, state, values, FaultReaction::SAFE, true);
  EXPECT_EQ(values, (Doubles{0.0, 0.0}));
}

TEST_F(PdEffortExecutorTest, SupportsDampOnlyWithAFaultDampingAboveZeroOnEveryJoint)
{
  configure({{"pd.stiffness", Doubles{10.0, 10.0}}, {"pd.damping", Doubles{1.0, 1.0}}});
  EXPECT_FALSE(pd.supports_fault_reaction(FaultReaction::DAMP));
  EXPECT_TRUE(pd.supports_fault_reaction(FaultReaction::NEUTRAL_COMMANDS));
  EXPECT_TRUE(pd.supports_fault_reaction(FaultReaction::HOLD));
  EXPECT_TRUE(pd.supports_fault_reaction(FaultReaction::SAFE));
  EXPECT_TRUE(pd.supports_fault_reaction(FaultReaction::ERROR));
  configure(
    {{"pd.stiffness", Doubles{10.0, 10.0}},
     {"pd.damping", Doubles{1.0, 1.0}},
     {"pd.fault_damping.a", 4.0},
     {"pd.fault_damping.b", 0.0}});
  EXPECT_FALSE(pd.supports_fault_reaction(FaultReaction::DAMP));
  configure(
    {{"pd.stiffness", Doubles{10.0, 10.0}},
     {"pd.damping", Doubles{1.0, 1.0}},
     {"pd.fault_damping.a", 4.0},
     {"pd.fault_damping.b", 2.0}});
  EXPECT_TRUE(pd.supports_fault_reaction(FaultReaction::DAMP));
  // A joint missing from the map has no damping.
  configure(
    {{"pd.stiffness", Doubles{10.0, 10.0}},
     {"pd.damping", Doubles{1.0, 1.0}},
     {"pd.fault_damping.a", 4.0}});
  EXPECT_FALSE(pd.supports_fault_reaction(FaultReaction::DAMP));
}

TEST_F(PdEffortExecutorTest, RejectsAFaultDampingForAnUnknownJointOrBelowZero)
{
  // A typo in a joint name must not leave the real joint undamped unnoticed.
  EXPECT_THROW(
    configure(
      {{"pd.stiffness", Doubles{10.0, 10.0}},
       {"pd.damping", Doubles{1.0, 1.0}},
       {"pd.fault_damping.a", 4.0},
       {"pd.fault_damping.c", 2.0}}),
    std::runtime_error);
  EXPECT_THROW(
    configure(
      {{"pd.stiffness", Doubles{10.0, 10.0}},
       {"pd.damping", Doubles{1.0, 1.0}},
       {"pd.fault_damping.a", -1.0}}),
    std::runtime_error);
}

TEST_F(PdEffortExecutorTest, RejectsNegativeGainsAndLimits)
{
  EXPECT_ANY_THROW(
    configure({{"pd.stiffness", Doubles{10.0, -1.0}}, {"pd.damping", Doubles{1.0, 1.0}}}));
  PdEffortExecutor other;
  EXPECT_ANY_THROW(other.configure(
    make_context(
      {{"pd.stiffness", Doubles{1.0, 1.0}},
       {"pd.damping", Doubles{1.0, 1.0}},
       {"pd.effort_limits.a", -5.0}}),
    commands, state));
}

TEST_F(PdEffortExecutorTest, RejectsAnEffortLimitForAnUnknownJoint)
{
  // A typo in a joint name must not leave the real joint unclamped unnoticed.
  EXPECT_THROW(
    configure(
      {{"pd.stiffness", Doubles{10.0, 10.0}},
       {"pd.damping", Doubles{1.0, 1.0}},
       {"pd.effort_limits.a", 4.0},
       {"pd.effort_limits.c", 2.0}}),
    std::runtime_error);
}

TEST(PdEffortExecutor, RejectsCommandsWithoutAPositionEntry)
{
  // Without `joints`, the joints are those with a position command: none drives nothing.
  DataStore commands, state;
  commands.add("a/effort");
  PdEffortExecutor pd;
  EXPECT_THROW(
    pd.configure(
      make_context({{"pd.stiffness", Doubles{}}, {"pd.damping", Doubles{}}}), commands, state),
    std::runtime_error);
}

TEST_F(PdEffortExecutorTest, RejectsMissingGainsAndSizeMismatch)
{
  EXPECT_THROW(configure({}), std::runtime_error);  // no gains from the policy nor parameters
  PdEffortExecutor other;
  EXPECT_THROW(
    other.configure(
      make_context({{"pd.stiffness", Doubles{1.0}}, {"pd.damping", Doubles{1.0, 1.0}}}), commands,
      state),
    std::runtime_error);
}

TEST(ReferenceInterfaceExecutor, WritesReceivedCommandsToPrefixedInterfaces)
{
  DataStore commands;
  DataStore state;
  for (const auto * n : {"a/position", "a/velocity", "a/stiffness", "b/position"})
  {
    commands.add(n);
  }
  policy_framework::ReferenceInterfaceExecutor ref;
  ref.configure(make_context({{"pd.prefix", "pid"}}), commands, state);
  // Default interfaces: position and velocity (e.g. pid_controller reference interfaces).
  EXPECT_EQ(
    ref.command_interfaces(), (StringArray{"pid/a/position", "pid/a/velocity", "pid/b/position"}));
  EXPECT_EQ(state.size(), 0u);

  Doubles values(3, 0.0);
  set(commands, "a/position", 1.5);
  set(commands, "b/position", -0.5);
  ref.write(commands, state, values);
  EXPECT_DOUBLE_EQ(values[0], 1.5);
  EXPECT_TRUE(std::isnan(values[1]));  // a/velocity never written: left unchanged
  EXPECT_DOUBLE_EQ(values[2], -0.5);
  ref.safe_values(values);
  EXPECT_TRUE(std::isnan(values[0]));  // the chained controller keeps its last reference
}

TEST(ReferenceInterfaceExecutor, RejectsInterfacesThatMatchNoCommandEntry)
{
  // A typo would otherwise give an executor that claims and writes nothing.
  DataStore commands, state;
  commands.add("a/position");
  policy_framework::ReferenceInterfaceExecutor ref;
  EXPECT_THROW(
    ref.configure(make_context({{"pd.interfaces", StringArray{"positon"}}}), commands, state),
    std::runtime_error);
}

TEST(ReferenceInterfaceExecutor, SupportsNeutralCommandsRecoverSafeAndErrorFaultReactionsOnly)
{
  DataStore commands;
  DataStore state;
  commands.add("a/position");
  policy_framework::ReferenceInterfaceExecutor ref;
  ref.configure(make_context({{"pd.prefix", "pid"}}), commands, state);
  EXPECT_TRUE(ref.supports_fault_reaction(FaultReaction::NEUTRAL_COMMANDS));
  EXPECT_TRUE(
    ref.supports_fault_reaction(FaultReaction::RECOVER));  // it keeps following the policy
  EXPECT_TRUE(ref.supports_fault_reaction(FaultReaction::SAFE));
  EXPECT_TRUE(ref.supports_fault_reaction(FaultReaction::ERROR));
  EXPECT_FALSE(ref.supports_fault_reaction(FaultReaction::HOLD));
  EXPECT_FALSE(ref.supports_fault_reaction(FaultReaction::DAMP));
  Doubles values(2, 1.0);
  ref.fault(commands, state, values, FaultReaction::SAFE, true);
  for (const double v : values)
  {
    EXPECT_TRUE(std::isnan(v));
  }  // the safe values
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
