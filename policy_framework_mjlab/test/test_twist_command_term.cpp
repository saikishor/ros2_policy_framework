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
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "policy_framework_mjlab/twist_command_term.hpp"
#include "rclcpp/rclcpp.hpp"

using policy_framework::DataStore;
using policy_framework::ModelInfo;
using policy_framework::TensorMap;
using policy_framework_mjlab::TwistCommandTerm;
using Twist = geometry_msgs::msg::Twist;

namespace
{

/// A node named @p name with the parameters @p params.
rclcpp_lifecycle::LifecycleNode::SharedPtr make_node(
  const std::string & name, const std::vector<rclcpp::Parameter> & params)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  return std::make_shared<rclcpp_lifecycle::LifecycleNode>(name, opts);
}

/// Configure a TwistCommandTerm "p.terms.command" on a node with the parameters @p params.
void configure(const std::string & name, const std::vector<rclcpp::Parameter> & params)
{
  DataStore state;
  TwistCommandTerm term;
  term.configure({make_node(name, params), "p.terms.command"}, ModelInfo{}, state);
}

/**
 * @brief Publish @p msg on @p topic, spinning @p node and computing @p term into @p out, until
 *        @p done() (at most 5 s).
 * @return The stamp of the last compute().
 */
template <typename Done>
double publish_until(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & topic,
  const Twist & msg, TwistCommandTerm & term, const DataStore & state, float * out, Done done)
{
  auto pub_node = std::make_shared<rclcpp::Node>(node->get_name() + std::string("_pub"));
  auto pub = pub_node->create_publisher<Twist>(topic, 10);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node->get_node_base_interface());
  double stamp = 0.0;
  for (int i = 0; i < 500 && !done(); ++i)
  {
    pub->publish(msg);
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    stamp = term.compute(state, TensorMap{}, out);
  }
  return stamp;
}

}  // namespace

TEST(TwistCommandTerm, IsLinearXYAngularZOfTheTopicAndZeroWhenAbsentOrStale)
{
  auto node = make_node(
    "test_twist_term",
    {{"p.terms.command.topic", "/test_twist_term"}, {"p.terms.command.timeout", 0.3}});
  DataStore state;
  TwistCommandTerm term;
  ASSERT_EQ(term.configure({node, "p.terms.command"}, ModelInfo{}, state), 3U);
  EXPECT_TRUE(term.user_command());

  // A policy must not wait for a velocity command to start: ready and zero without one.
  float out[3] = {9.0F, 9.0F, 9.0F};
  EXPECT_TRUE(term.ready(state));
  // A zero command is generated now, so it is stamped now.
  double before = node->now().seconds();
  EXPECT_GE(term.compute(state, TensorMap{}, out), before);
  EXPECT_FLOAT_EQ(out[0], 0.0F);
  EXPECT_FLOAT_EQ(out[1], 0.0F);
  EXPECT_FLOAT_EQ(out[2], 0.0F);

  Twist msg;
  msg.linear.x = 0.6;
  msg.linear.y = -0.1;
  msg.linear.z = 5.0;  // not part of the mjlab command
  msg.angular.z = 0.3;
  const double stamp =
    publish_until(node, "/test_twist_term", msg, term, state, out, [&]() { return out[0] > 0.5F; });
  EXPECT_GT(stamp, before);
  EXPECT_FLOAT_EQ(out[0], 0.6F);
  // A Twist has no header: the command in effect is stamped with its receive time.
  EXPECT_DOUBLE_EQ(term.compute(state, TensorMap{}, out), term.receive_time());
  EXPECT_FLOAT_EQ(out[0], 0.6F);
  EXPECT_FLOAT_EQ(out[1], -0.1F);
  EXPECT_FLOAT_EQ(out[2], 0.3F);

  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  before = node->now().seconds();
  EXPECT_GE(term.compute(state, TensorMap{}, out), before);
  EXPECT_FLOAT_EQ(out[0], 0.0F);
  EXPECT_FLOAT_EQ(out[2], 0.0F);
}

TEST(TwistCommandTerm, RejectsADisabledTimeout)
{
  // Without a timeout a lost operator would keep the last command applied for ever.
  EXPECT_ANY_THROW(configure("test_twist_no_timeout", {{"p.terms.command.timeout", 0.0}}));
}

TEST(TwistCommandTerm, IsZeroWhileTheSafetyEntryIsZero)
{
  auto node =
    make_node("test_twist_term_safety", {{"p.terms.command.topic", "/test_twist_term_safety"}});
  DataStore state;
  const auto safe = state.add("safety/safe");
  state.set(safe, 1.0, 0.0);
  TwistCommandTerm term;
  ASSERT_EQ(
    term.configure({node, "p.terms.command", nullptr, "safety/safe"}, ModelInfo{}, state), 3U);

  Twist msg;
  msg.linear.x = 0.6;
  float out[3] = {};
  publish_until(
    node, "/test_twist_term_safety", msg, term, state, out, [&]() { return out[0] > 0.5F; });
  ASSERT_FLOAT_EQ(out[0], 0.6F);

  state.set(safe, 0.0, 0.0);
  term.compute(state, TensorMap{}, out);
  EXPECT_FLOAT_EQ(out[0], 0.0F);
}

TEST(TwistCommandTerm, WritesTheChosenComponentsClampedToTheirRange)
{
  auto node = make_node(
    "test_twist_components",
    {{"p.terms.command.topic", "/test_twist_term_components"},
     {"p.terms.command.components", std::vector<std::string>{"linear.z", "linear.x", "angular.y"}},
     {"p.terms.command.range.linear.x", std::vector<double>{-0.3, 0.5}},
     {"p.terms.command.range.angular.y", std::vector<double>{-0.4, 1.0}}});
  DataStore state;
  TwistCommandTerm term;
  ASSERT_EQ(term.configure({node, "p.terms.command"}, ModelInfo{}, state), 3U);

  Twist msg;
  msg.linear.x = 0.6;    // above its range
  msg.linear.z = 7.0;    // no range: as is
  msg.angular.y = -0.9;  // below its (asymmetric) range
  float out[3] = {};
  publish_until(
    node, "/test_twist_term_components", msg, term, state, out, [&]() { return out[1] > 0.4F; });
  EXPECT_FLOAT_EQ(out[0], 7.0F);
  EXPECT_FLOAT_EQ(out[1], 0.5F);
  EXPECT_FLOAT_EQ(out[2], -0.4F);
}

TEST(TwistCommandTerm, IsZeroForANonFiniteComponent)
{
  // A malformed command must not make the observation, and so the policy output, non-finite.
  auto node = make_node(
    "test_twist_term_nan", {{"p.terms.command.topic", "/test_twist_term_nan"},
                            {"p.terms.command.range.linear.x", std::vector<double>{-1.0, 1.0}}});
  DataStore state;
  TwistCommandTerm term;
  ASSERT_EQ(term.configure({node, "p.terms.command"}, ModelInfo{}, state), 3U);

  Twist msg;
  msg.linear.x = std::nan("");  // clamped NaN stays NaN
  msg.angular.z = 0.3;
  float out[3] = {9.0F, 9.0F, 9.0F};
  publish_until(
    node, "/test_twist_term_nan", msg, term, state, out,
    [&]() { return term.receive_time() > 0.0; });
  ASSERT_GT(term.receive_time(), 0.0);
  term.compute(state, TensorMap{}, out);
  EXPECT_FLOAT_EQ(out[0], 0.0F);
  EXPECT_FLOAT_EQ(out[1], 0.0F);
  EXPECT_FLOAT_EQ(out[2], 0.0F);
}

TEST(TwistCommandTerm, RejectsInvalidComponentsOrRanges)
{
  using Names = std::vector<std::string>;
  using Range = std::vector<double>;
  EXPECT_THROW(
    configure("twist_unknown", {{"p.terms.command.components", Names{"linear.w"}}}),
    std::runtime_error);
  EXPECT_THROW(
    configure("twist_range_size", {{"p.terms.command.range.linear.x", Range{0.5}}}),
    std::runtime_error);
  EXPECT_THROW(
    configure("twist_range_order", {{"p.terms.command.range.linear.x", Range{0.5, -0.5}}}),
    std::runtime_error);
  // linear.z is not among the default components: a typo would leave it unbounded.
  EXPECT_THROW(
    configure("twist_range_unlisted", {{"p.terms.command.range.linear.z", Range{-0.2, 0.2}}}),
    std::runtime_error);
  EXPECT_NO_THROW(
    configure("twist_range_ok", {{"p.terms.command.range.angular.z", Range{-0.8, 0.8}}}));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
