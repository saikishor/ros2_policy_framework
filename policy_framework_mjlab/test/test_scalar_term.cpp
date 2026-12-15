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
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "policy_framework_mjlab/scalar_term.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

using policy_framework::DataStore;
using policy_framework::ModelInfo;
using policy_framework::TensorMap;
using policy_framework_mjlab::ScalarTerm;

namespace
{

rclcpp_lifecycle::LifecycleNode::SharedPtr make_node(
  const std::string & name, const std::vector<rclcpp::Parameter> & params = {})
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  return std::make_shared<rclcpp_lifecycle::LifecycleNode>(name, opts);
}

float value_of(ScalarTerm & term)
{
  float out = -1.0F;
  term.compute(DataStore{}, TensorMap{}, &out);
  return out;
}

}  // namespace

TEST(ScalarTerm, IsNotReadyUntilAValueIsSet)
{
  auto node = make_node("test_scalar_default");
  DataStore state;
  ScalarTerm term;
  // Unset (NaN) by default: configures, but holds the policy until the operator sets a value.
  ASSERT_EQ(term.configure({node, "p.terms.mass"}, ModelInfo{}, state), 1U);
  EXPECT_FALSE(term.ready(state));

  EXPECT_TRUE(node->set_parameter({"p.terms.mass.value", 0.0}).successful);
  EXPECT_TRUE(term.ready(state));
  EXPECT_FLOAT_EQ(value_of(term), 0.0F);
}

TEST(ScalarTerm, AnExplicitNanValueIsUnset)
{
  DataStore state;
  ScalarTerm term;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  ASSERT_EQ(
    term.configure(
      {make_node("test_scalar_nan", {{"p.terms.mass.value", nan}}), "p.terms.mass"}, ModelInfo{},
      state),
    1U);
  EXPECT_FALSE(term.ready(state));
}

TEST(ScalarTerm, ParameterSetsTheValueAtRuntimeWithoutReactivation)
{
  auto node = make_node("test_scalar_param", {{"p.terms.mass.value", 1.5}});
  DataStore state;
  ScalarTerm term;
  term.configure({node, "p.terms.mass"}, ModelInfo{}, state);
  EXPECT_TRUE(term.ready(state));
  EXPECT_FLOAT_EQ(value_of(term), 1.5F);

  EXPECT_TRUE(node->set_parameter({"p.terms.mass.value", 3.0}).successful);
  EXPECT_FLOAT_EQ(value_of(term), 3.0F);

  // A non-finite value would make the policy output non-finite, and a set term cannot be unset.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(node->set_parameter({"p.terms.mass.value", nan}).successful);
  EXPECT_TRUE(term.ready(state));
  EXPECT_FLOAT_EQ(value_of(term), 3.0F);
}

TEST(ScalarTerm, RejectsANonFiniteInitialValue)
{
  DataStore state;
  ScalarTerm term;
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_THROW(
    term.configure(
      {make_node("test_scalar_inf", {{"p.terms.mass.value", inf}}), "p.terms.mass"}, ModelInfo{},
      state),
    std::runtime_error);
}

TEST(ScalarTerm, TopicSetsTheValueAndNonFiniteMessagesAreIgnored)
{
  auto node = make_node("test_scalar_topic", {{"p.terms.mass.topic", "/test_scalar_topic"}});
  DataStore state;
  ScalarTerm term;
  term.configure({node, "p.terms.mass"}, ModelInfo{}, state);
  EXPECT_FALSE(term.ready(state));  // no parameter: unset until a message arrives

  auto pub_node = std::make_shared<rclcpp::Node>("test_scalar_topic_pub");
  auto pub = pub_node->create_publisher<std_msgs::msg::Float64>("/test_scalar_topic", 10);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  // Publish @p v until the term reads @p expected, at most @p cycles times (10 ms each).
  auto publish_until = [&](double v, float expected, int cycles)
  {
    std_msgs::msg::Float64 msg;
    msg.data = v;
    // Negated: an unset (NaN) value is never close to @p expected.
    for (int i = 0; i < cycles && !(std::abs(value_of(term) - expected) <= 1e-6F); ++i)
    {
      pub->publish(msg);
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };
  publish_until(2.0, 2.0F, 300);
  EXPECT_TRUE(term.ready(state));
  EXPECT_FLOAT_EQ(value_of(term), 2.0F);

  // Ignored: the last valid value is kept (spin a while to let it arrive).
  publish_until(std::numeric_limits<double>::quiet_NaN(), -1.0F, 50);
  EXPECT_FLOAT_EQ(value_of(term), 2.0F);

  // The parameter still changes it after a message (the latest of both wins).
  EXPECT_TRUE(node->set_parameter({"p.terms.mass.value", 0.5}).successful);
  EXPECT_FLOAT_EQ(value_of(term), 0.5F);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
