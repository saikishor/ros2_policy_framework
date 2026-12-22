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
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "stamped_command_term_fixture.hpp"

using geometry_msgs::msg::PointStamped;
using Names = std::vector<std::string>;
using Values = std::vector<float>;
using Fixture = policy_framework_mjlab_test::StampedCommandTermFixture<PointStamped>;

namespace
{

constexpr char kPlugin[] = "policy_framework_mjlab/PositionCommandTerm";

PointStamped message(
  double x, double y, double z, int sec = 0, const std::string & frame = "base_link")
{
  PointStamped msg;
  msg.header.frame_id = frame;
  msg.header.stamp.sec = sec;
  msg.point.x = x;
  msg.point.y = y;
  msg.point.z = z;
  return msg;
}

}  // namespace

TEST(PositionCommandTerm, IsTheNeutralPositionUntilACommandArrives)
{
  Fixture f(kPlugin, "test_position_values", {0.1, 0.2, 0.3});
  EXPECT_EQ(f.dim(), 3U);
  EXPECT_TRUE(f.user_command());
  EXPECT_TRUE(f.ready());  // a policy does not wait for a command
  const double before = f.now();
  EXPECT_EQ(f.values(), (Values{0.1F, 0.2F, 0.3F}));
  EXPECT_GE(f.stamp, before);

  f.send(message(1.0, -2.0, 3.0, 42));
  EXPECT_EQ(f.values(), (Values{1.0F, -2.0F, 3.0F}));
  EXPECT_DOUBLE_EQ(f.stamp, 42.0);
}

TEST(PositionCommandTerm, IsNeutralOnANonFiniteCommand)
{
  Fixture f(kPlugin, "test_position_invalid", {0.1, 0.2, 0.3});
  f.send(message(1.0, 2.0, 3.0));
  EXPECT_EQ(f.values(), (Values{1.0F, 2.0F, 3.0F}));
  // The second one is finite as a double, infinite as the float the model gets.
  for (const double y : {std::numeric_limits<double>::quiet_NaN(), 1e300})
  {
    f.send(message(0.0, y, 0.0));
    EXPECT_EQ(f.values(), (Values{0.1F, 0.2F, 0.3F}));
  }
}

TEST(PositionCommandTerm, RefusesAMissingOrInvalidNeutral)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto & neutral : {std::vector<double>{}, {0.0, 0.0}, {0.0, nan, 0.0}})
  {
    EXPECT_THROW(Fixture(kPlugin, "test_position_neutral", neutral), std::runtime_error);
  }
}

TEST(PositionCommandTerm, IsTransformedFromALinkToTheTargetFrameAsTheJointsMove)
{
  Fixture f(kPlugin, "test_position_transform", {0.1, 0.2, 0.3});
  f.send(message(1.0, 2.0, 3.0, 42, "imu_link"));
  EXPECT_EQ(f.values(), (Values{0.1F, 0.2F, 0.3F}));  // no joint state yet

  // With the joints at zero, imu_link is at (1, 0, 1) in base_link, yawed by 90 degrees.
  f.move_j1(0.0);
  auto p = f.values();
  EXPECT_NEAR(p[0], -1.0, 1e-6);
  EXPECT_NEAR(p[1], 1.0, 1e-6);
  EXPECT_NEAR(p[2], 4.0, 1e-6);
  EXPECT_DOUBLE_EQ(f.stamp, 42.0);

  // The same message: the goal stays fixed to imu_link, which turned by 90 degrees about base_link.
  f.move_j1(M_PI / 2);
  p = f.values();
  EXPECT_NEAR(p[0], -1.0, 1e-6);
  EXPECT_NEAR(p[1], -1.0, 1e-6);
  EXPECT_NEAR(p[2], 4.0, 1e-6);
}

TEST(PositionCommandTerm, IsNeutralOnAFrameThatCannotBeTransformed)
{
  Fixture f(kPlugin, "test_position_unknown_frame", {0.1, 0.2, 0.3});
  f.move_j1(0.0);
  for (const auto * frame : {"odom", ""})
  {
    f.send(message(1.0, 2.0, 3.0, 0, frame));
    EXPECT_EQ(f.values(), (Values{0.1F, 0.2F, 0.3F}));
    f.send(message(1.0, 2.0, 3.0));
    EXPECT_EQ(f.values(), (Values{1.0F, 2.0F, 3.0F}));
  }
}

TEST(PositionCommandTerm, NeedsNoKinematicsForMessagesInTheTargetFrame)
{
  // Not a link of the robot either.
  Fixture f(kPlugin, "test_position_no_kinematics", {0.1, 0.2, 0.3}, "odom", false);
  f.send(message(1.0, 2.0, 3.0, 0, "odom"));
  EXPECT_EQ(f.values(), (Values{1.0F, 2.0F, 3.0F}));
  f.send(message(1.0, 2.0, 3.0, 0, "base_link"));
  EXPECT_EQ(f.values(), (Values{0.1F, 0.2F, 0.3F}));
}

TEST(PositionCommandTerm, RefusesAMissingTargetFrame)
{
  EXPECT_THROW(
    Fixture(kPlugin, "test_position_no_target", {0.0, 0.0, 0.0}, ""), std::runtime_error);
}

TEST(PositionCommandTerm, WritesTheCommandAndTheNeutralInTheOrderOfTheComponents)
{
  Fixture f(
    kPlugin, "test_position_components", {0.1, 0.2, 0.3}, "base_link", true, Names{"z", "x", "y"});
  EXPECT_EQ(f.values(), (Values{0.1F, 0.2F, 0.3F}));  // given in that order already
  f.send(message(1.0, 2.0, 3.0));
  EXPECT_EQ(f.values(), (Values{3.0F, 1.0F, 2.0F}));
  // The transform is made before: (1, 2, 3) of imu_link is (-1, 1, 4) in base_link.
  f.move_j1(0.0);
  f.send(message(1.0, 2.0, 3.0, 0, "imu_link"));
  const auto p = f.values();
  EXPECT_NEAR(p[0], 4.0, 1e-6);
  EXPECT_NEAR(p[1], -1.0, 1e-6);
  EXPECT_NEAR(p[2], 1.0, 1e-6);
}

TEST(PositionCommandTerm, WritesOnlyTheComponentsListed)
{
  Fixture f(kPlugin, "test_position_subset", {0.3, 0.1}, "base_link", true, Names{"z", "x"});
  EXPECT_EQ(f.dim(), 2U);
  EXPECT_EQ(f.values(), (Values{0.3F, 0.1F}));
  // y is not written: its value does not matter.
  f.send(message(1.0, std::numeric_limits<double>::quiet_NaN(), 3.0));
  EXPECT_EQ(f.values(), (Values{3.0F, 1.0F}));
  // But it counts in a transform, made before: (1, 2, 3) of imu_link is (-1, 1, 4) in base_link.
  f.move_j1(0.0);
  f.send(message(1.0, 2.0, 3.0, 0, "imu_link"));
  const auto p = f.values();
  EXPECT_NEAR(p[0], 4.0, 1e-6);
  EXPECT_NEAR(p[1], -1.0, 1e-6);
  f.send(message(1.0, std::numeric_limits<double>::quiet_NaN(), 3.0, 0, "imu_link"));
  EXPECT_EQ(f.values(), (Values{0.3F, 0.1F}));
}

TEST(PositionCommandTerm, RefusesANeutralThatIsNotOneValuePerComponent)
{
  for (const auto & neutral : {std::vector<double>{0.0}, {0.0, 0.0, 0.0}})
  {
    EXPECT_THROW(
      Fixture(kPlugin, "test_position_subset_neutral", neutral, "base_link", true, Names{"x", "y"}),
      std::runtime_error);
  }
}

TEST(PositionCommandTerm, RefusesNoneRepeatedOrUnknownComponents)
{
  for (const auto & names : {Names{}, Names{"x", "x"}, Names{"x", "w"}, Names{"x", "y", "z", "x"}})
  {
    // One value per component, so that only the components can be refused.
    const std::vector<double> neutral(names.size(), 0.0);
    EXPECT_THROW(
      Fixture(kPlugin, "test_position_bad_components", neutral, "base_link", true, names),
      std::runtime_error);
  }
}

TEST(PositionCommandTerm, HoldsTheControlledFrameWhereItWasWithoutACommand)
{
  Fixture f(kPlugin, "test_position_controlled", {}, "base_link", true, std::nullopt, "imu_link");
  EXPECT_FALSE(f.ready());  // where the link is comes with the first joint state
  const auto expect_values = [&f](double x, double y, double z)
  {
    const auto p = f.values();
    EXPECT_NEAR(p[0], x, 1e-6);
    EXPECT_NEAR(p[1], y, 1e-6);
    EXPECT_NEAR(p[2], z, 1e-6);
  };

  f.move_j1(0.0);
  EXPECT_TRUE(f.ready());
  expect_values(1.0, 0.0, 1.0);
  f.move_j1(M_PI / 2);  // now at (0, 1, 1): following it would let the robot drift
  expect_values(1.0, 0.0, 1.0);

  f.send(message(1.0, 2.0, 3.0));
  expect_values(1.0, 2.0, 3.0);
  // Lost: held where the link is now, not where it was at first, nor at the last command.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  f.send(message(nan, 2.0, 3.0));
  expect_values(0.0, 1.0, 1.0);
  f.move_j1(0.0);
  expect_values(0.0, 1.0, 1.0);
  f.send(message(nan, 2.0, 3.0));  // not a command either: nothing new was lost
  expect_values(0.0, 1.0, 1.0);

  f.activate();
  expect_values(1.0, 0.0, 1.0);
}

TEST(PositionCommandTerm, HoldsOnlyTheComponentsOfTheControlledFrame)
{
  Fixture f(
    kPlugin, "test_position_controlled_subset", {}, "base_link", true, Names{"z", "y"}, "imu_link");
  f.move_j1(M_PI / 6);  // imu_link at (cos, sin, 1)
  const auto p = f.values();
  ASSERT_EQ(p.size(), 2U);
  EXPECT_NEAR(p[0], 1.0, 1e-6);
  EXPECT_NEAR(p[1], 0.5, 1e-6);
}

TEST(PositionCommandTerm, RefusesAControlledFrameThatCannotBeHeld)
{
  const auto configure = [](
                           const std::vector<double> & neutral, const std::string & target,
                           bool with_kinematics, const std::string & controlled)
  {
    Fixture(
      kPlugin, "test_position_bad_controlled", neutral, target, with_kinematics, std::nullopt,
      controlled);
  };
  EXPECT_NO_THROW(configure({}, "base_link", true, "imu_link"));
  EXPECT_THROW(configure({0.0, 0.0, 0.0}, "base_link", true, "imu_link"), std::runtime_error);
  EXPECT_THROW(configure({}, "base_link", false, "imu_link"), std::runtime_error);
  EXPECT_THROW(configure({}, "base_link", true, "hand"), std::runtime_error);
  EXPECT_THROW(configure({}, "odom", true, "imu_link"), std::runtime_error);
  // Always at the origin of itself: it would follow the robot.
  EXPECT_THROW(configure({}, "imu_link", true, "imu_link"), std::runtime_error);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
