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

#include <memory>
#include <string>
#include <vector>

#include "policy_framework/interfaces/plugin_context.hpp"
#include "rclcpp/rclcpp.hpp"

using policy_framework::PluginContext;
using policy_framework::unknown_parameter;
using Names = std::vector<std::string>;

namespace
{

PluginContext make_context(const std::vector<rclcpp::Parameter> & params)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  return {std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_plugin_context", opts), "p"};
}

}  // namespace

TEST(UnknownParameter, FindsAnOverrideOfAGroupNamingNothingKnown)
{
  const auto ctx = make_context({{"p.kp.a", 1.0}, {"p.kp.c", 1.0}, {"p.other", 1.0}});
  EXPECT_EQ(unknown_parameter(ctx, "kp", Names{"a", "b"}), "p.kp.c");
  EXPECT_EQ(unknown_parameter(ctx, "kp", Names{"a", "c"}), std::nullopt);
  EXPECT_EQ(unknown_parameter(ctx, "kd", Names{}), std::nullopt);
  // Not nested: nothing under a name.
  const auto under = make_context({{"p.kp.a.x", 1.0}});
  EXPECT_EQ(unknown_parameter(under, "kp", Names{"a"}), "p.kp.a.x");
}

TEST(UnknownParameter, AcceptsNestedParametersUnderAKnownNameEvenWithDots)
{
  const auto ctx = make_context({{"p.terms.base.lin_vel.scale", 1.0}});
  EXPECT_EQ(unknown_parameter(ctx, "terms", Names{"base.lin_vel"}, true), std::nullopt);
  EXPECT_EQ(unknown_parameter(ctx, "terms", Names{"base"}, true), std::nullopt);
  EXPECT_EQ(
    unknown_parameter(ctx, "terms", Names{"base.lin"}, true), "p.terms.base.lin_vel.scale");
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
