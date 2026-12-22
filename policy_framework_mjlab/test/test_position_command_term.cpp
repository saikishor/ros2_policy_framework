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
#include <stdexcept>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "stamped_command_term_fixture.hpp"

using geometry_msgs::msg::PointStamped;
using Values = std::vector<float>;
using Fixture = policy_framework_mjlab_test::StampedCommandTermFixture<PointStamped>;

namespace
{

constexpr char kPlugin[] = "policy_framework_mjlab/PositionCommandTerm";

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

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
