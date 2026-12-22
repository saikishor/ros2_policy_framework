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

#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "stamped_command_term_fixture.hpp"

using geometry_msgs::msg::QuaternionStamped;
using Names = std::vector<std::string>;
using Values = std::vector<float>;
using Fixture = policy_framework_mjlab_test::StampedCommandTermFixture<QuaternionStamped>;

namespace
{

constexpr char kPlugin[] = "policy_framework_mjlab/QuaternionCommandTerm";

QuaternionStamped message(
  double w, double x, double y, double z, int sec, const std::string & frame = "base_link")
{
  QuaternionStamped msg;
  msg.header.frame_id = frame;
  msg.header.stamp.sec = sec;
  msg.quaternion.w = w;
  msg.quaternion.x = x;
  msg.quaternion.y = y;
  msg.quaternion.z = z;
  return msg;
}

}  // namespace

TEST(QuaternionCommandTerm, WritesNormalizedQuaternionsScalarFirst)
{
  // The neutral one is written the same way, and is given w first too.
  Fixture f(kPlugin, "test_quaternion_values", {0.0, 0.0, 0.0, 2.0});
  EXPECT_EQ(f.dim(), 4U);
  EXPECT_TRUE(f.user_command());
  EXPECT_TRUE(f.ready());
  EXPECT_EQ(f.values(), (Values{0.0F, 0.0F, 0.0F, 1.0F}));

  // Four different components of norm 10: neither the order nor the scale can go unnoticed.
  f.send(message(1.0, -3.0, 4.0, 8.602325267042627, 42));
  const auto q = f.values();
  EXPECT_FLOAT_EQ(q[0], 0.1F);
  EXPECT_FLOAT_EQ(q[1], -0.3F);
  EXPECT_FLOAT_EQ(q[2], 0.4F);
  EXPECT_FLOAT_EQ(q[3], 0.8602325267F);
  EXPECT_DOUBLE_EQ(f.stamp, 42.0);
}

TEST(QuaternionCommandTerm, KeepsTheSign)
{
  Fixture f(kPlugin, "test_quaternion_sign", {1.0, 0.0, 0.0, 0.0});
  f.send(message(-1.0, 0.0, 0.0, 0.0, 1));
  EXPECT_FLOAT_EQ(f.values()[0], -1.0F);
}

TEST(QuaternionCommandTerm, IsNeutralOnAQuaternionThatIsNoOrientation)
{
  Fixture f(kPlugin, "test_quaternion_invalid", {1.0, 0.0, 0.0, 0.0});
  f.send(message(0.0, 1.0, 0.0, 0.0, 1));
  EXPECT_EQ(f.values(), (Values{0.0F, 1.0F, 0.0F, 0.0F}));
  // The norm of the last one overflows: dividing by it would give zeros, not a rotation.
  for (const double y : {0.0, std::numeric_limits<double>::quiet_NaN(), 1e300})
  {
    f.send(message(0.0, 0.0, y, 0.0, 2));
    EXPECT_EQ(f.values(), (Values{1.0F, 0.0F, 0.0F, 0.0F}));
  }
}

TEST(QuaternionCommandTerm, RefusesANeutralThatIsNoOrientation)
{
  for (const auto & neutral : {std::vector<double>{}, {0.0, 0.0, 0.0, 0.0}})
  {
    EXPECT_THROW(Fixture(kPlugin, "test_quaternion_neutral", neutral), std::runtime_error);
  }
}

TEST(QuaternionCommandTerm, IsRotatedFromALinkToTheTargetFrame)
{
  Fixture f(kPlugin, "test_quaternion_transform", {1.0, 0.0, 0.0, 0.0});
  // Half a turn about x of imu_link, which is yawed by 90 degrees in base_link (joints at zero).
  f.send(message(0.0, 1.0, 0.0, 0.0, 1, "imu_link"));
  f.move_j1(0.0);
  const auto q = f.values();
  EXPECT_NEAR(q[0], 0.0, 1e-6);
  EXPECT_NEAR(q[1], M_SQRT1_2, 1e-6);
  EXPECT_NEAR(q[2], M_SQRT1_2, 1e-6);
  EXPECT_NEAR(q[3], 0.0, 1e-6);
}

TEST(QuaternionCommandTerm, IsRotatedByTheShortestRotationBetweenTheFrames)
{
  Fixture f(kPlugin, "test_quaternion_transform_sign", {1.0, 0.0, 0.0, 0.0});
  f.send(message(1.0, 0.0, 0.0, 0.0, 1, "link1"));
  // Same sign on both sides of 120 degrees, where the conversion of a matrix changes branch.
  for (const double yaw : {-1.9, -2.3, 2.3})
  {
    f.move_j1(yaw);
    const auto q = f.values();
    EXPECT_NEAR(q[0], std::cos(yaw / 2), 1e-6) << yaw;
    EXPECT_NEAR(q[3], std::sin(yaw / 2), 1e-6) << yaw;
  }
}

TEST(QuaternionCommandTerm, WritesTheOrderOfTheRosMessageWhenAsked)
{
  Fixture f(
    kPlugin, "test_quaternion_components", {0.0, 0.0, 0.0, 2.0}, "base_link", true,
    Names{"x", "y", "z", "w"});
  EXPECT_EQ(f.values(), (Values{0.0F, 0.0F, 0.0F, 1.0F}));  // the identity, in that order
  // The same components as in the default order test.
  f.send(message(1.0, -3.0, 4.0, 8.602325267042627, 1));
  const auto q = f.values();
  EXPECT_FLOAT_EQ(q[0], -0.3F);
  EXPECT_FLOAT_EQ(q[1], 0.4F);
  EXPECT_FLOAT_EQ(q[2], 0.8602325267F);
  EXPECT_FLOAT_EQ(q[3], 0.1F);
}

TEST(QuaternionCommandTerm, RefusesAPartOfAQuaternion)
{
  // A valid neutral if it were three values of a position.
  EXPECT_THROW(
    Fixture(
      kPlugin, "test_quaternion_part", {1.0, 0.0, 0.0}, "base_link", true, Names{"w", "x", "y"}),
    std::runtime_error);
}

TEST(QuaternionCommandTerm, HoldsTheOrientationOfTheControlledFrameWithTheSignOfTheCommand)
{
  Fixture f(kPlugin, "test_quaternion_controlled", {}, "base_link", true, std::nullopt, "imu_link");
  const auto expect_yaw = [&f](double yaw, double sign)
  {
    const auto q = f.values();
    EXPECT_NEAR(q[0], sign * std::cos(yaw / 2), 1e-6);
    EXPECT_NEAR(q[1], 0.0, 1e-6);
    EXPECT_NEAR(q[2], 0.0, 1e-6);
    EXPECT_NEAR(q[3], sign * std::sin(yaw / 2), 1e-6);
  };
  const auto lose_the_command = [&f]() { f.send(message(0.0, 0.0, 0.0, 0.0, 1)); };

  f.move_j1(0.0);  // imu_link is yawed by 90 degrees in base_link
  expect_yaw(M_PI / 2, 1.0);

  // The same rotation with the other sign is far away for the policy: no jump when it is lost.
  f.send(message(-1.0, 0.0, 0.0, -1.0, 1));
  expect_yaw(M_PI / 2, -1.0);
  f.move_j1(0.2);
  lose_the_command();
  expect_yaw(M_PI / 2 + 0.2, -1.0);

  f.send(message(1.0, 0.0, 0.0, 1.0, 1));
  expect_yaw(M_PI / 2, 1.0);
  lose_the_command();
  expect_yaw(M_PI / 2 + 0.2, 1.0);
}

TEST(QuaternionCommandTerm, ForgetsTheSignOfTheCommandOnActivation)
{
  Fixture f(
    kPlugin, "test_quaternion_controlled_again", {}, "base_link", true, std::nullopt, "imu_link");
  f.move_j1(0.0);
  f.send(message(-1.0, 0.0, 0.0, -1.0, 1));
  EXPECT_LT(f.values()[0], 0.0F);
  f.activate();
  f.send(message(0.0, 0.0, 0.0, 0.0, 1));
  EXPECT_NEAR(f.values()[0], M_SQRT1_2, 1e-6);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
