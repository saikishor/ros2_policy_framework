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

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "stamped_command_term_fixture.hpp"

using geometry_msgs::msg::PoseStamped;
using Names = std::vector<std::string>;
using Values = std::vector<float>;
using Fixture = policy_framework_terms_test::StampedCommandTermFixture<PoseStamped>;

namespace
{

constexpr char kPlugin[] = "policy_framework_terms/PoseCommandTerm";

/// A pose at (1, -2, 3) with the unnormalized orientation (w, x, y, z) = (0, 0, 2, 0).
PoseStamped message(int sec)
{
  PoseStamped msg;
  msg.header.frame_id = "base_link";
  msg.header.stamp.sec = sec;
  msg.pose.position.x = 1.0;
  msg.pose.position.y = -2.0;
  msg.pose.position.z = 3.0;
  msg.pose.orientation.w = 0.0;
  msg.pose.orientation.y = 2.0;
  return msg;
}

const Values kValues{1.0F, -2.0F, 3.0F, 0.0F, 0.0F, 1.0F, 0.0F};
const std::vector<double> kNeutral{0.1, 0.2, 0.3, 2.0, 0.0, 0.0, 0.0};
const Values kNeutralValues{0.1F, 0.2F, 0.3F, 1.0F, 0.0F, 0.0F, 0.0F};

}  // namespace

TEST(PoseCommandTerm, WritesThePositionThenTheNormalizedQuaternionScalarFirst)
{
  Fixture f(kPlugin, "test_pose_values", kNeutral);
  EXPECT_EQ(f.dim(), 7U);
  EXPECT_TRUE(f.user_command());
  EXPECT_TRUE(f.ready());
  EXPECT_EQ(f.values(), kNeutralValues);

  f.send(message(42));
  EXPECT_EQ(f.values(), kValues);
  EXPECT_DOUBLE_EQ(f.stamp, 42.0);
}

TEST(PoseCommandTerm, IsNeutralAsAWholeOnAnInvalidPositionOrOrientation)
{
  Fixture f(kPlugin, "test_pose_invalid", kNeutral);
  auto bad_orientation = message(1);
  bad_orientation.pose.orientation.y = 0.0;
  auto bad_position = message(2);
  bad_position.pose.position.z = std::numeric_limits<double>::quiet_NaN();
  for (const auto & bad : {bad_orientation, bad_position})
  {
    f.send(message(3));
    EXPECT_EQ(f.values(), kValues);
    f.send(bad);
    EXPECT_EQ(f.values(), kNeutralValues);
  }
}

TEST(PoseCommandTerm, IsTransformedToATargetFrameThatIsNotTheRootLink)
{
  Fixture f(kPlugin, "test_pose_transform", kNeutral, "imu_link");
  f.send(message(1));
  // Already in the target frame: not transformed, unlike the message.
  EXPECT_EQ(f.values(), kNeutralValues);

  // With the joints at zero, imu_link is at (1, 0, 1) in base_link, yawed by 90 degrees.
  f.move_j1(0.0);
  const auto v = f.values();
  const std::vector<double> expected{-2.0, 0.0, 2.0, 0.0, M_SQRT1_2, M_SQRT1_2, 0.0};
  ASSERT_EQ(v.size(), expected.size());
  for (size_t i = 0; i < v.size(); ++i)
  {
    EXPECT_NEAR(v[i], expected[i], 1e-6) << i;
  }
}

TEST(PoseCommandTerm, WritesTheCommandAndTheNeutralInTheOrderOfTheComponents)
{
  // The orientation first, in the order of the message.
  Fixture f(
    kPlugin, "test_pose_components", {0.0, 0.0, 0.0, 2.0, 0.1, 0.2, 0.3}, "base_link", true,
    Names{"qx", "qy", "qz", "qw", "x", "y", "z"});
  EXPECT_EQ(f.values(), (Values{0.0F, 0.0F, 0.0F, 1.0F, 0.1F, 0.2F, 0.3F}));
  f.send(message(1));
  EXPECT_EQ(f.values(), (Values{0.0F, 1.0F, 0.0F, 0.0F, 1.0F, -2.0F, 3.0F}));
}

TEST(PoseCommandTerm, WritesThePositionAloneWhateverTheOrientation)
{
  Fixture f(kPlugin, "test_pose_position_only", {0.2, 0.1}, "base_link", true, Names{"y", "x"});
  EXPECT_EQ(f.dim(), 2U);
  EXPECT_EQ(f.values(), (Values{0.2F, 0.1F}));
  auto msg = message(1);
  msg.pose.orientation.y = 0.0;  // no rotation, but not written
  f.send(msg);
  EXPECT_EQ(f.values(), (Values{-2.0F, 1.0F}));
  // With the joints at zero, imu_link is at (1, 0, 1) in base_link, yawed by 90 degrees.
  f.move_j1(0.0);
  msg.header.frame_id = "imu_link";
  f.send(msg);
  const auto p = f.values();
  EXPECT_NEAR(p[0], 1.0, 1e-6);
  EXPECT_NEAR(p[1], 3.0, 1e-6);
}

TEST(PoseCommandTerm, WritesTheOrientationWithAPartOfThePosition)
{
  Fixture f(
    kPlugin, "test_pose_height", {0.3, 2.0, 0.0, 0.0, 0.0}, "base_link", true,
    Names{"z", "qw", "qx", "qy", "qz"});
  EXPECT_EQ(f.values(), (Values{0.3F, 1.0F, 0.0F, 0.0F, 0.0F}));
  f.send(message(1));
  EXPECT_EQ(f.values(), (Values{3.0F, 0.0F, 0.0F, 1.0F, 0.0F}));
}

TEST(PoseCommandTerm, RefusesAPartOfTheQuaternion)
{
  // As many neutral values as components, so that only the components can be refused.
  EXPECT_THROW(
    Fixture(
      kPlugin, "test_pose_part", {0.0, 0.0, 0.0, 1.0}, "base_link", true,
      Names{"x", "y", "z", "qw"}),
    std::runtime_error);
}

TEST(PoseCommandTerm, HoldsThePoseOfTheControlledFrameWhereTheCommandWasLost)
{
  for (const auto & components : {std::optional<Names>(), std::optional<Names>({"y", "x"})})
  {
    Fixture f(kPlugin, "test_pose_controlled", {}, "base_link", true, components, "imu_link");
    EXPECT_FALSE(f.ready());
    const auto expect_values = [&](std::vector<double> expected)
    {
      if (components)
      {
        expected = {expected[1], expected[0]};
      }
      const auto v = f.values();
      ASSERT_EQ(v.size(), expected.size());
      for (size_t i = 0; i < v.size(); ++i)
      {
        EXPECT_NEAR(v[i], expected[i], 1e-6) << i;
      }
    };
    // With the joints at zero, imu_link is at (1, 0, 1) in base_link, yawed by 90 degrees.
    const std::vector<double> start{1.0, 0.0, 1.0, M_SQRT1_2, 0.0, 0.0, M_SQRT1_2};
    f.move_j1(0.0);
    EXPECT_TRUE(f.ready());
    expect_values(start);
    f.move_j1(M_PI / 2);
    expect_values(start);

    f.send(message(1));
    EXPECT_EQ(f.values().size(), f.dim());
    auto lost = message(2);
    lost.pose.position.x = std::numeric_limits<double>::quiet_NaN();
    f.send(lost);
    expect_values({0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0});
  }
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
