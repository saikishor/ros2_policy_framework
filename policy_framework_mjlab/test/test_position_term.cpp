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

#include <limits>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "stamped_term_fixture.hpp"

using geometry_msgs::msg::PointStamped;
using Values = std::vector<float>;
using Fixture = policy_framework_mjlab_test::StampedTermFixture<PointStamped>;

namespace
{

constexpr char kPlugin[] = "policy_framework_mjlab/PositionTerm";

PointStamped message(double x, double y, double z, int sec = 0)
{
  PointStamped msg;
  msg.header.stamp.sec = sec;
  msg.point.x = x;
  msg.point.y = y;
  msg.point.z = z;
  return msg;
}

}  // namespace

TEST(PositionTerm, WritesThePositionWithItsHeaderStamp)
{
  Fixture f(kPlugin, "test_position_values");
  EXPECT_EQ(f.dim(), 3U);
  EXPECT_FALSE(f.ready());  // no message yet

  f.send(message(1.0, -2.0, 3.0, 42));
  ASSERT_TRUE(f.ready());
  EXPECT_EQ(f.values(), (Values{1.0F, -2.0F, 3.0F}));
  EXPECT_DOUBLE_EQ(f.stamp, 42.0);
}

TEST(PositionTerm, AMessageWithoutStampIsStampedWithItsReceiveTime)
{
  Fixture f(kPlugin, "test_position_unstamped");
  f.send(message(1.0, 2.0, 3.0));
  ASSERT_TRUE(f.ready());
  f.values();
  EXPECT_DOUBLE_EQ(f.stamp, f.receive_time());
}

TEST(PositionTerm, IgnoresNonFiniteMessagesAndKeepsTheLastValidOne)
{
  Fixture f(kPlugin, "test_position_invalid");
  f.send(message(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 1));
  EXPECT_FALSE(f.ready());

  f.send(message(1.0, 2.0, 3.0, 2));
  ASSERT_TRUE(f.ready());
  // Finite as a double, infinite as the float the model gets.
  f.send(message(0.0, 1e300, 0.0, 3));
  EXPECT_TRUE(f.ready());
  EXPECT_EQ(f.values(), (Values{1.0F, 2.0F, 3.0F}));
  EXPECT_DOUBLE_EQ(f.stamp, 2.0);  // of the message the value came from
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
