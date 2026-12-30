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

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "hosts/runner_faults.hpp"
#include "policy_framework/hosts/policy_runner.hpp"
#include "policy_framework_msgs/msg/active_policies.hpp"
#include "policy_framework_msgs/msg/mock_fault.hpp"
#include "policy_framework_msgs/msg/safety_status_array.hpp"
#include "policy_framework_msgs/srv/list_policies.hpp"
#include "policy_framework_msgs/srv/switch_policy.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/logging.h"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

using policy_framework::FaultReaction;
using policy_framework::PolicyPipeline;
using policy_framework::PolicyRunner;
using StringArray = std::vector<std::string>;

namespace
{

const char kModel[] = TEST_MODELS_DIR "/affine.onnx";

// Two policies on the affine test model: actions = [p1 + p3 + 0.5, 2 p2 + p3 - 0.5]
std::vector<rclcpp::Parameter> runner_params(const std::string & topic)
{
  return {
    {"sources", StringArray{"js"}},
    {"js.type", "policy_framework/JointStateSource"},
    {"js.topic", topic},
    {"policies", StringArray{"walk", "jump"}},
    {"walk.preprocessor", "policy_framework/ConcatPreprocessor"},
    {"walk.input_entries", StringArray{"j1/position", "j2/position", "j3/position"}},
    {"walk.model_path", kModel},
    {"walk.postprocessor", "policy_framework/SplitPostprocessor"},
    {"walk.output_entries", StringArray{"j1/position", "j2/position"}},
    {"jump.preprocessor", "policy_framework/ConcatPreprocessor"},
    {"jump.input_entries", StringArray{"j3/position", "j2/position", "j1/position"}},
    {"jump.model_path", kModel},
    {"jump.postprocessor", "policy_framework/SplitPostprocessor"},
    {"jump.output_entries", StringArray{"j1/position", "j2/position"}},
    {"jump.max_steps", 1},
    {"jump.interruptible", false},
  };
}

class PolicyRunnerTest : public ::testing::Test
{
protected:
  void configure(
    const std::vector<rclcpp::Parameter> & params, const std::string & robot_description = "")
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides(params);
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("runner", opts);
    helper = std::make_shared<rclcpp::Node>("helper");
    exec.add_node(node->get_node_base_interface());
    exec.add_node(helper);
    runner.configure(node, true, robot_description, step_in_other_thread);
  }

  bool step_in_other_thread = false;

  void spin_for(std::chrono::milliseconds d)
  {
    const auto end = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < end)
    {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  double command(const std::string & n)
  {
    return runner.commands().get(runner.commands().index(n));
  }

  /// Call the runner's service `/runner/<name>` with @p req, as an operator would.
  template <typename Srv>
  typename Srv::Response::SharedPtr call(
    const std::string & name,
    typename Srv::Request::SharedPtr req = std::make_shared<typename Srv::Request>())
  {
    auto client = helper->create_client<Srv>("/runner/" + name);
    EXPECT_TRUE(client->wait_for_service(std::chrono::seconds(2)));
    auto future = client->async_send_request(req);
    EXPECT_EQ(
      exec.spin_until_future_complete(future, std::chrono::seconds(2)),
      rclcpp::FutureReturnCode::SUCCESS);
    return future.get();
  }

  /// Call ~/switch_policy to @p name.
  policy_framework_msgs::srv::SwitchPolicy::Response::SharedPtr switch_to(const std::string & name)
  {
    auto req = std::make_shared<policy_framework_msgs::srv::SwitchPolicy::Request>();
    req->policy_name = name;
    return call<policy_framework_msgs::srv::SwitchPolicy>("switch_policy", req);
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node;
  rclcpp::Node::SharedPtr helper;
  rclcpp::executors::SingleThreadedExecutor exec;
  PolicyRunner runner;
};

}  // namespace

TEST_F(PolicyRunnerTest, RunsPolicyFedByTopicSourceAndSwitchesViaService)
{
  configure(runner_params("/runner_js"));
  runner.restart();  // as the host does when activated
  EXPECT_TRUE(runner.unprovided_state().empty());
  EXPECT_EQ(runner.commands().size(), 2u);

  runner.read_sources(0.0);
  EXPECT_EQ(runner.step(), PolicyPipeline::Status::WAITING_FOR_DATA);

  auto pub = helper->create_publisher<sensor_msgs::msg::JointState>("/runner_js", 10);
  sensor_msgs::msg::JointState js;
  js.name = {"j1", "j2", "j3"};
  js.position = {1.0, 2.0, 3.0};
  for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i)
  {
    spin_for(std::chrono::milliseconds(10));
  }
  pub->publish(js);
  spin_for(std::chrono::milliseconds(100));

  runner.read_sources(0.0);
  ASSERT_EQ(runner.step(), PolicyPipeline::Status::OK);
  EXPECT_DOUBLE_EQ(command("j1/position"), 1.0 + 3.0 + 0.5);
  EXPECT_DOUBLE_EQ(command("j2/position"), 2 * 2.0 + 3.0 - 0.5);

  const auto res = switch_to("jump");
  EXPECT_TRUE(res->success) << res->message;

  ASSERT_EQ(runner.step(), PolicyPipeline::Status::OK);
  EXPECT_EQ(runner.pipeline().active_policy(), "jump");
  EXPECT_DOUBLE_EQ(command("j1/position"), 3.0 + 1.0 + 0.5);
  runner.step();  // max_steps reached on the previous step: back to the default
  EXPECT_EQ(runner.pipeline().active_policy(), "walk");
}

TEST(PolicyRunnerApi, HostsGetAReadOnlyPipeline)
{
  // A mutable pipeline would let a host restart() or hold() it behind the runner's back,
  // bypassing its latched safety reactions; switches go through request_switch().
  using Pipeline = decltype(std::declval<PolicyRunner &>().pipeline());
  static_assert(std::is_const_v<std::remove_reference_t<Pipeline>>, "pipeline() must be const");
}

TEST_F(PolicyRunnerTest, RefusesASwitchWhileTheHostIsInactive)
{
  // An accepted switch would be dropped by the restart() of the next activation.
  configure(runner_params("/runner_switch_inactive"));
  auto res = switch_to("jump");
  EXPECT_FALSE(res->success);
  EXPECT_NE(res->message.find("not active"), std::string::npos) << res->message;

  runner.restart();
  res = switch_to("jump");
  EXPECT_TRUE(res->success) << res->message;

  runner.deactivate();
  res = switch_to("walk");
  EXPECT_FALSE(res->success);
}

TEST_F(PolicyRunnerTest, ListsTheLoadedPolicies)
{
  configure(runner_params("/runner_js_list"));
  const auto policies = call<policy_framework_msgs::srv::ListPolicies>("list_policies")->policies;
  ASSERT_EQ(policies.size(), 2u);
  EXPECT_EQ(policies[0].name, "walk");
  EXPECT_EQ(policies[0].preprocessor, "policy_framework/ConcatPreprocessor");
  EXPECT_EQ(policies[0].inference, "policy_framework/OnnxInference");
  EXPECT_EQ(policies[0].postprocessor, "policy_framework/SplitPostprocessor");
  EXPECT_EQ(policies[0].max_steps, 0);
  EXPECT_TRUE(policies[0].interruptible);
  EXPECT_EQ(policies[1].name, "jump");
  EXPECT_EQ(policies[1].max_steps, 1);
  EXPECT_FALSE(policies[1].interruptible);
}

class ActivePoliciesTest : public PolicyRunnerTest, public ::testing::WithParamInterface<bool>
{
protected:
  // Subscribes like a late joiner would: the topic is latched.
  void subscribe()
  {
    sub = helper->create_subscription<policy_framework_msgs::msg::ActivePolicies>(
      "/runner/active_policies", rclcpp::QoS(1).transient_local(),
      [this](policy_framework_msgs::msg::ActivePolicies::ConstSharedPtr m)
      { received.push_back(m->policies); });
  }
  /// Spin until a message arrives; @return its policies (empty when none arrived).
  StringArray next()
  {
    for (int i = 0; i < 200 && received.empty(); ++i)
    {
      spin_for(std::chrono::milliseconds(5));
    }
    if (received.empty())
    {
      return {};
    }
    auto front = received.front();
    received.erase(received.begin());
    return front;
  }

  rclcpp::Subscription<policy_framework_msgs::msg::ActivePolicies>::SharedPtr sub;
  std::vector<StringArray> received;
};

TEST_P(ActivePoliciesTest, PublishesTheActivePolicyWhenItChanges)
{
  step_in_other_thread = GetParam();
  configure(runner_params(GetParam() ? "/runner_js_active_thread" : "/runner_js_active"));
  runner.restart();  // as the host does when activated
  runner.step();     // waiting for data, but the policy is active
  subscribe();
  EXPECT_EQ(next(), StringArray{"walk"});

  std::string message;
  ASSERT_TRUE(runner.request_switch("jump", message)) << message;
  runner.step();
  EXPECT_EQ(next(), StringArray{"jump"});
  runner.step();  // unchanged: nothing published
  spin_for(std::chrono::milliseconds(50));
  EXPECT_TRUE(received.empty());
  runner.restart();  // as on a host activation: back to the default at the next step
  runner.step();
  EXPECT_EQ(next(), StringArray{"walk"});
}

INSTANTIATE_TEST_SUITE_P(StepThread, ActivePoliciesTest, ::testing::Bool());

/// runner_params() plus a third, ordinary policy 'run' and @p extra.
std::vector<rclcpp::Parameter> three_policies(
  const std::string & topic, const std::vector<rclcpp::Parameter> & extra)
{
  auto params = runner_params(topic);
  params.erase(
    std::find_if(
      params.begin(), params.end(), [](const auto & p) { return p.get_name() == "policies"; }));
  params.insert(
    params.end(), {
                    {"policies", StringArray{"walk", "jump", "run"}},
                    {"run.preprocessor", "policy_framework/ConcatPreprocessor"},
                    {"run.input_entries", StringArray{"j1/position", "j2/position", "j3/position"}},
                    {"run.model_path", kModel},
                    {"run.postprocessor", "policy_framework/SplitPostprocessor"},
                    {"run.output_entries", StringArray{"j1/position", "j2/position"}},
                  });
  params.insert(params.end(), extra.begin(), extra.end());
  return params;
}

TEST_F(PolicyRunnerTest, ActivationStartsTheActivationPolicySetAtRuntime)
{
  configure(three_policies("/runner_js_activation", {{"activation_policy", "run"}}));
  runner.restart();  // as the host does when activated
  runner.step();
  EXPECT_EQ(runner.pipeline().active_policy(), "run");

  node->set_parameter({"activation_policy", "walk"});
  runner.deactivate();
  runner.restart();
  runner.step();
  EXPECT_EQ(runner.pipeline().active_policy(), "walk");

  // Refused when set, so that it never takes effect at an activation.
  EXPECT_FALSE(node->set_parameter({"activation_policy", "nope"}).successful);
  EXPECT_FALSE(node->set_parameter({"activation_policy", "jump"}).successful);
  EXPECT_EQ(node->get_parameter("activation_policy").as_string(), "walk");
}

TEST_F(PolicyRunnerTest, ActivationResumesTheLastPolicyWhenAsked)
{
  configure(three_policies(
    "/runner_js_resume", {{"activation_policy", "run"}, {"resume_last_policy", true}}));
  runner.restart();  // first activation: nothing to resume yet
  runner.step();
  ASSERT_EQ(runner.pipeline().active_policy(), "run");
  std::string message;
  ASSERT_TRUE(runner.request_switch("walk", message)) << message;
  runner.step();
  runner.deactivate();
  runner.restart();
  runner.step();
  EXPECT_EQ(runner.pipeline().active_policy(), "walk");

  // Deactivated during a max_steps motion: back to the policy it returns to, not the motion.
  ASSERT_TRUE(runner.request_switch("jump", message)) << message;
  runner.step();
  ASSERT_EQ(runner.pipeline().active_policy(), "jump");
  runner.deactivate();
  runner.restart();
  runner.step();
  EXPECT_EQ(runner.pipeline().active_policy(), "walk");

  node->set_parameter({"resume_last_policy", false});
  runner.deactivate();
  runner.restart();
  runner.step();
  EXPECT_EQ(runner.pipeline().active_policy(), "run");
}

TEST_F(PolicyRunnerTest, RejectsAnActivationPolicyThatCannotStart)
{
  // Unknown, or a max_steps / non-interruptible motion the default policy could not be either.
  rclcpp::NodeOptions opts;
  for (const auto * name : {"nope", "jump"})
  {
    PolicyRunner r;
    opts.parameter_overrides(
      three_policies("/runner_js_bad_activation", {{"activation_policy", name}}));
    auto n = std::make_shared<rclcpp_lifecycle::LifecycleNode>("bad_activation", opts);
    EXPECT_THROW(r.configure(n), std::exception) << name;
  }
}

TEST_F(PolicyRunnerTest, ReportsStateEntriesNoSourceProvides)
{
  auto params = runner_params("/runner_js2");
  params.push_back({"js.joints", StringArray{"j1", "j2"}});
  configure(params);
  EXPECT_EQ(runner.unprovided_state(), StringArray{"j3/position"});
}

TEST_F(PolicyRunnerTest, StateEntriesOfAConstantSourceAreNotClaimed)
{
  // j3 does not exist on this robot: the policy sees it fixed, the controller claims nothing.
  auto params = runner_params("/runner_js_constant");
  for (auto & p : params)
  {
    if (p.get_name() == "sources")
    {
      p = {"sources", StringArray{"js", "fixed"}};
    }
  }
  params.push_back({"js.joints", StringArray{"j1", "j2"}});
  params.push_back({"fixed.type", "policy_framework/ConstantSource"});
  params.push_back({"fixed.entries", StringArray{"j3/position"}});
  params.push_back({"fixed.values", std::vector<double>{0.5}});
  configure(params);
  EXPECT_TRUE(runner.unprovided_state().empty());
}

// Two StateBoundsCheck instances on entries no source provides, set directly in the state.
std::vector<rclcpp::Parameter> safety_params(
  const std::string & topic, const std::string & hot_reaction, const std::string & error_reaction)
{
  auto params = runner_params(topic);
  const std::vector<rclcpp::Parameter> more = {
    {"safety_checks", StringArray{"hot", "errors"}},
    {"hot.type", "policy_framework/StateBoundsCheck"},
    {"hot.prefixes", StringArray{"j1"}},
    {"hot.interfaces", StringArray{"temperature"}},
    {"hot.temperature.max", 80.0},
    {"errors.type", "policy_framework/StateBoundsCheck"},
    {"errors.prefixes", StringArray{"j1", "j2"}},
    {"errors.interfaces", StringArray{"error_code"}},
    {"errors.error_code.min", 0.0},
    {"errors.error_code.max", 0.0},
  };
  params.insert(params.end(), more.begin(), more.end());
  // Empty: the check keeps the default reaction.
  if (!hot_reaction.empty())
  {
    params.push_back({"hot.on_fault", hot_reaction});
  }
  if (!error_reaction.empty())
  {
    params.push_back({"errors.on_fault", error_reaction});
  }
  return params;
}

class RunnerSafetyTest : public PolicyRunnerTest
{
protected:
  void set(const std::string & name, double v)
  {
    runner.state().set(runner.state().index(name), v, 1.0);
  }
  void upside_down()
  {
    set("imu/orientation.x", 1.0);
    set("imu/orientation.y", 0.0);
    set("imu/orientation.z", 0.0);
    set("imu/orientation.w", 0.0);
  }
  double neutral()
  {
    return runner.state().get(runner.state().index(policy_framework::kNeutralCommandsEntry));
  }
  /// Call ~/reset_safety, as an operator would; the runner applies it in apply_safety_reset().
  void request_reset()
  {
    const auto res = call<std_srvs::srv::Trigger>("reset_safety");
    EXPECT_TRUE(res->success) << res->message;
  }
};

TEST_F(RunnerSafetyTest, AResetRecoversALatchedReactionOnceTheCheckPasses)
{
  configure(safety_params("/runner_reset_latch", "damp", "error"));
  EXPECT_FALSE(runner.apply_safety_reset());  // nothing requested
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
  set("j1/temperature", 70.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
  request_reset();
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);  // applied by the host only
  EXPECT_TRUE(runner.apply_safety_reset());  // a stop was latched: the policy restarts
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  EXPECT_FALSE(runner.apply_safety_reset());  // applied once
}

TEST_F(RunnerSafetyTest, RefusesASwitchWhileAStopIsLatched)
{
  // The policy does not step while stopped, and the reset restarts the default policy.
  configure(safety_params("/runner_switch_latched", "damp", "neutral_commands"));
  runner.restart();
  set("j1/temperature", 85.0);
  ASSERT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
  auto res = switch_to("jump");
  EXPECT_FALSE(res->success);
  EXPECT_NE(res->message.find("reset_safety"), std::string::npos) << res->message;

  set("j1/temperature", 70.0);
  request_reset();
  ASSERT_TRUE(runner.apply_safety_reset());
  res = switch_to("jump");
  EXPECT_TRUE(res->success) << res->message;
}

TEST_F(RunnerSafetyTest, NeutralCommandsDoNotRefuseASwitch)
{
  configure(safety_params("/runner_switch_neutral", "neutral_commands", "error"));
  runner.restart();
  set("j1/temperature", 85.0);
  ASSERT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
  const auto res = switch_to("jump");
  EXPECT_TRUE(res->success) << res->message;  // the policy keeps running
}

TEST_F(RunnerSafetyTest, AResetWhileTheCheckStillFailsLatchesAgainAtOnce)
{
  configure(safety_params("/runner_reset_failing", "damp", "error"));
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
  request_reset();
  EXPECT_TRUE(runner.apply_safety_reset());
  // The same cycle's update_safety(): the policy never runs on the unsafe state.
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
}

TEST_F(RunnerSafetyTest, AResetLiftsPersistingNeutralCommandsWithoutRestartingThePolicy)
{
  auto params = runner_params("/runner_reset_neutral");
  const std::vector<rclcpp::Parameter> more = {
    {"safety_checks", StringArray{"encoders"}},
    {"encoders.type", "policy_framework/EncoderMismatchCheck"},
    {"encoders.joints", StringArray{"j1"}},
    {"encoders.tolerance", 0.1},
    {"encoders.persist", true},
    {"encoders.on_fault", "neutral_commands"},
  };
  params.insert(params.end(), more.begin(), more.end());
  configure(params);
  set("j1/absolute_position", 1.0);
  set("j1/position", 1.5);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
  set("j1/position", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);  // persists
  EXPECT_DOUBLE_EQ(neutral(), 1.0);
  request_reset();
  // Only neutral commands: the policy kept running on its inputs, so it goes on.
  EXPECT_FALSE(runner.apply_safety_reset());
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  EXPECT_DOUBLE_EQ(neutral(), 0.0);
}

TEST_F(RunnerSafetyTest, RejectsPersistWithLog)
{
  // Persisting a fault that is only logged would report it long after its cause is gone.
  const auto params = [this](const std::string & ns, bool persist)
  {
    auto p = runner_params(ns);
    const std::vector<rclcpp::Parameter> more = {
      {"safety_checks", StringArray{"encoders"}},
      {"encoders.type", "policy_framework/EncoderMismatchCheck"},
      {"encoders.joints", StringArray{"j1"}},
      {"encoders.tolerance", 0.1},
      {"encoders.persist", persist},
      {"encoders.on_fault", "log"},
    };
    p.insert(p.end(), more.begin(), more.end());
    return p;
  };
  EXPECT_ANY_THROW(configure(params("/runner_persist_log", true)));
  EXPECT_NO_THROW(configure(params("/runner_no_persist_log", false)));
}

TEST_F(RunnerSafetyTest, LoadsAStateValueCheckWatchingActuatorModesAndTheHardwareSafeFlag)
{
  // What rl_safety_controller watched: an actuator mode in error or a false robot/is_safe.
  auto params = runner_params("/runner_state_value");
  const std::vector<rclcpp::Parameter> more = {
    {"safety_checks", StringArray{"actuators"}},
    {"actuators.type", "policy_framework/StateValueCheck"},
    {"actuators.prefixes", StringArray{"j1", "robot"}},
    {"actuators.interfaces", StringArray{"mode", "is_safe"}},
    {"actuators.mode.fault_values", std::vector<int64_t>{103}},
    {"actuators.is_safe.fault_values", std::vector<int64_t>{0}},
    {"actuators.on_fault", "neutral_commands"},
  };
  params.insert(params.end(), more.begin(), more.end());
  configure(params);
  set("j1/mode", 3.0);
  set("robot/is_safe", 1.0);
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  set("j1/mode", 103.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
  set("j1/mode", 3.0);
  set("robot/is_safe", 0.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
}

TEST_F(RunnerSafetyTest, ARestartDropsAPendingResetRequest)
{
  configure(safety_params("/runner_reset_restart", "damp", "error"));
  request_reset();   // e.g. while the host is inactive
  runner.restart();  // its activation already starts afresh
  EXPECT_FALSE(runner.apply_safety_reset());
}

TEST_F(RunnerSafetyTest, LoadsTheSafetyChecksAndRegistersWhatTheyRead)
{
  configure(safety_params("/runner_safety_load", "neutral_commands", "error"));
  const auto missing = runner.unprovided_state();
  for (const auto * n : {"j1/temperature", "j1/error_code", "j2/error_code"})
  {
    EXPECT_NE(std::find(missing.begin(), missing.end(), n), missing.end()) << n;
  }
  const auto reactions = runner.fault_reactions();
  for (const auto r : {FaultReaction::NEUTRAL_COMMANDS, FaultReaction::ERROR})
  {
    EXPECT_NE(std::find(reactions.begin(), reactions.end(), r), reactions.end());
  }
}

TEST_F(RunnerSafetyTest, NeutralCommandsLiftOnceTheCheckPassesAgain)
{
  configure(safety_params("/runner_safety_neutral", "neutral_commands", "error"));
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());  // nothing received: nothing to check
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
  EXPECT_DOUBLE_EQ(neutral(), 1.0);
  set("j1/temperature", 70.0);
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  EXPECT_DOUBLE_EQ(neutral(), 0.0);
}

TEST_F(RunnerSafetyTest, LogOnlyFlagsAFailingCheckAndClearsOnceItPasses)
{
  configure(safety_params("/runner_safety_log", "log", "error"));
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::LOG);
  EXPECT_DOUBLE_EQ(neutral(), 0.0);  // user commands are still followed
  set("j1/temperature", 70.0);
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());  // not latched
}

TEST_F(RunnerSafetyTest, AnyOtherReactionWinsOverLog)
{
  configure(safety_params("/runner_safety_log_neutral", "log", "neutral_commands"));
  set("j1/temperature", 85.0);
  set("j1/error_code", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);

  configure(safety_params("/runner_safety_log_safe", "log", "safe"));
  set("j1/temperature", 85.0);
  set("j1/error_code", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::SAFE);
}

TEST_F(RunnerSafetyTest, RejectsLogWhereThePolicyWouldActOnBadData)
{
  // A failed step or a stale input: logging alone would keep commanding from bad data.
  for (const auto & [name, value] : std::vector<std::pair<std::string, std::string>>{
         {"on_policy_failure", "log"},
         {"js.max_age_on_fault", "log"},
         {"safety.input_age_on_fault", "log"}})
  {
    auto params = runner_params("/runner_safety_log_refused");
    params.push_back({"js.max_age", 0.2});
    params.push_back({"safety.max_input_age", 0.2});
    params.push_back({name, value});
    EXPECT_ANY_THROW(configure(params)) << name;
  }
}

TEST_F(RunnerSafetyTest, OtherReactionsAreLatchedUntilRestarted)
{
  configure(safety_params("/runner_safety_latch", "damp", "error"));
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
  set("j1/temperature", 70.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);
  runner.restart();
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
}

TEST_F(RunnerSafetyTest, OnlyEverEscalatesAndTheMostSevereFailingCheckWins)
{
  configure(safety_params("/runner_safety_escalate", "neutral_commands", "safe"));
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
  set("j2/error_code", 3.0);  // both fail: SAFE is more severe
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::SAFE);
  EXPECT_DOUBLE_EQ(neutral(), 0.0);  // latched: the policy is not followed any more
  set("j2/error_code", 0.0);
  set("j1/temperature", 70.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::SAFE);  // never back
}

TEST_F(RunnerSafetyTest, ACheckWithoutItsOwnReactionIsAnError)
{
  configure(safety_params("/runner_safety_default", "", ""));
  set("j1/error_code", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::ERROR);
}

TEST_F(RunnerSafetyTest, APolicyFailureHasItsOwnReaction)
{
  using Status = policy_framework::PolicyPipeline::Status;
  configure(runner_params("/runner_safety_host_default"));
  EXPECT_EQ(runner.finish_step(Status::ERROR, 1.0), FaultReaction::ERROR);  // by default

  auto params = runner_params("/runner_safety_host");
  params.push_back({"on_policy_failure", "damp"});
  configure(params);
  EXPECT_EQ(runner.finish_step(Status::ERROR, 1.0), FaultReaction::DAMP);
  const auto reactions = runner.fault_reactions();
  EXPECT_NE(std::find(reactions.begin(), reactions.end(), FaultReaction::DAMP), reactions.end());
}

TEST_F(RunnerSafetyTest, FinishingAStepLatchesAFailureOnlyWhenItFailed)
{
  using Status = policy_framework::PolicyPipeline::Status;
  auto params = runner_params("/runner_safety_finish_step");
  params.push_back({"on_policy_failure", "damp"});
  configure(params);
  // No input with a max_age: nothing to react to after a step that wrote commands or waited.
  EXPECT_EQ(runner.finish_step(Status::OK, 1.0), std::nullopt);
  EXPECT_EQ(runner.finish_step(Status::WAITING_FOR_DATA, 1.0), std::nullopt);
  EXPECT_EQ(runner.finish_step(Status::ERROR, 1.0), FaultReaction::DAMP);
}

TEST_F(RunnerSafetyTest, RejectsNeutralCommandsForAPolicyFailure)
{
  // Neutral commands keep the policy running: no answer when the policy itself failed.
  auto params = runner_params("/runner_safety_host_neutral");
  params.push_back({"on_policy_failure", "neutral_commands"});
  EXPECT_ANY_THROW(configure(params));
}

TEST_F(RunnerSafetyTest, ThereIsNoGlobalOnFault)
{
  // Every check states its reaction; a global default would hide it.
  auto params = safety_params("/runner_safety_no_global", "", "");
  params.push_back({"on_fault", "hold"});  // not a parameter: ignored
  configure(params);
  set("j1/error_code", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::ERROR);
}

TEST_F(RunnerSafetyTest, AsksForTheReactionOfTheVerdictWhenDeclared)
{
  auto params = safety_params("/runner_safety_verdict", "neutral_commands", "neutral_commands");
  params.push_back({"errors.escalation.count", 2});
  params.push_back({"errors.escalation.on_fault", "error"});
  configure(params);
  const auto reactions = runner.fault_reactions();
  EXPECT_NE(std::find(reactions.begin(), reactions.end(), FaultReaction::ERROR), reactions.end());
  set("j1/error_code", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
  set("j2/error_code", 1.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::ERROR);
}

namespace
{
// Whether T has an accessible policy_failure() / set_neutral_commands(): access is checked in
// SFINAE, so a private member is not detected.
template <typename T, typename = void>
struct exposes_policy_failure : std::false_type
{
};
template <typename T>
struct exposes_policy_failure<
  T, std::void_t<decltype(std::declval<T &>().policy_failure(std::string()))>> : std::true_type
{
};
template <typename T, typename = void>
struct exposes_set_neutral_commands : std::false_type
{
};
template <typename T>
struct exposes_set_neutral_commands<
  T, std::void_t<decltype(std::declval<T &>().set_neutral_commands(true, 0.0))>> : std::true_type
{
};
}  // namespace

TEST(PolicyRunnerApi, HostsCannotBypassTheFaultHandling)
{
  // Hosts report a failed step with finish_step() and neutral commands follow update_safety().
  static_assert(!exposes_policy_failure<PolicyRunner>::value, "policy_failure() must be private");
  static_assert(
    !exposes_set_neutral_commands<PolicyRunner>::value, "set_neutral_commands() must be private");
}

TEST(PolicyRunnerInputAges, ListsEveryInputOlderThanItsMaxAgeAndFindsTheMostSevere)
{
  using policy_framework::InputStamp;
  // name, stamp, from_previous_outputs, user_command, receive_time, max_age, max_age_on_fault
  const policy_framework::InputStamps stamps = {
    {"a", 9.0, false, false, 9.0, 0.5, FaultReaction::HOLD},
    {"b", 9.9, false, false, 9.9, 0.5, FaultReaction::SAFE},
    {"never", 0.0, false, false, 0.0, 0.1, FaultReaction::ERROR},  // nothing received yet
  };
  std::vector<size_t> stale;
  EXPECT_FALSE(policy_framework::stale_inputs(stamps, 9.2, stale).has_value());
  EXPECT_TRUE(stale.empty());
  EXPECT_EQ(policy_framework::stale_inputs(stamps, 10.6, stale), 1U);  // b is more severe
  EXPECT_EQ(stale, (std::vector<size_t>{0, 1}));
  const auto reason = policy_framework::stale_inputs_reason(stamps, stale, "walk", 10.6);
  for (const auto * text : {"'a'", "'b'", "walk", "max_age"})
  {
    EXPECT_NE(reason.find(text), std::string::npos) << text << " in " << reason;
  }
}

TEST(PolicyRunnerInputAges, FindsTheMostSevereInputOlderThanItsMaxAge)
{
  using policy_framework::InputStamp;
  // name, stamp, from_previous_outputs, user_command, receive_time, max_age, max_age_on_fault
  const policy_framework::InputStamps stamps = {
    {"a", 9.0, false, false, 9.0, 0.5, FaultReaction::HOLD},
    {"b", 9.9, false, false, 9.9, 0.5, FaultReaction::SAFE},
    {"never", 0.0, false, false, 0.0, 0.1, FaultReaction::ERROR},      // nothing received yet
    {"unlimited", 1.0, false, false, 1.0, 0.0, FaultReaction::ERROR},  // no max_age
  };
  std::vector<size_t> stale;
  EXPECT_FALSE(policy_framework::stale_inputs(stamps, 9.2, stale).has_value());
  EXPECT_EQ(policy_framework::stale_inputs(stamps, 10.0, stale), 0U);  // a only
  EXPECT_EQ(policy_framework::stale_inputs(stamps, 10.6, stale), 1U);  // a and b: b is more severe
}

TEST(PolicyRunnerReaction, AnUndeclaredReactionOfAVerdictIsAnError)
{
  using policy_framework::SafetyCheck;
  const std::vector<FaultReaction> declared{FaultReaction::DAMP};
  EXPECT_EQ(
    policy_framework::reaction_of({false, std::nullopt}, FaultReaction::HOLD, declared),
    FaultReaction::HOLD);
  EXPECT_EQ(
    policy_framework::reaction_of({false, FaultReaction::DAMP}, FaultReaction::HOLD, declared),
    FaultReaction::DAMP);
  EXPECT_EQ(
    policy_framework::reaction_of({false, FaultReaction::SAFE}, FaultReaction::HOLD, declared),
    FaultReaction::ERROR);
}

TEST_F(RunnerSafetyTest, RunsTheMonitorWithItsOwnReactions)
{
  auto params = runner_params("/runner_safety_monitor");
  params.push_back({"safety.max_input_age", 0.2});
  params.push_back({"safety.input_age_on_fault", "safe"});
  configure(params);
  EXPECT_FALSE(runner.update_safety(9.9, 10.0).has_value());
  EXPECT_EQ(runner.update_safety(9.7, 10.0), FaultReaction::SAFE);
}

// Tilt, checked first by the monitor, with the milder reaction; the input age with a stop.
std::vector<rclcpp::Parameter> two_monitor_checks(const std::string & topic)
{
  auto params = runner_params(topic);
  params.push_back({"safety.max_tilt", 0.5});
  params.push_back({"safety.imu", "imu"});
  params.push_back({"safety.tilt_on_fault", "neutral_commands"});
  params.push_back({"safety.max_input_age", 0.2});
  params.push_back({"safety.input_age_on_fault", "safe"});
  return params;
}

TEST_F(RunnerSafetyTest, RunsEveryMonitorCheckAndTheMostSevereWins)
{
  configure(two_monitor_checks("/runner_safety_monitor_all"));
  upside_down();
  EXPECT_EQ(runner.update_safety(9.9, 10.0), FaultReaction::NEUTRAL_COMMANDS);
  EXPECT_EQ(runner.update_safety(9.7, 10.0), FaultReaction::SAFE);  // both fail
}

TEST_F(RunnerSafetyTest, FaultsWhenASourceStopsReceivingForLongerThanItsMaxAge)
{
  auto params = runner_params("/runner_safety_max_age");
  params.push_back({"js.max_age", 0.2});
  params.push_back({"js.max_age_on_fault", "safe"});
  configure(params);
  const auto reactions = runner.fault_reactions();
  EXPECT_NE(std::find(reactions.begin(), reactions.end(), FaultReaction::SAFE), reactions.end());
  const double now = node->now().seconds();
  EXPECT_FALSE(runner.update_safety(0.0, now + 10.0).has_value());  // nothing received yet

  auto pub = helper->create_publisher<sensor_msgs::msg::JointState>("/runner_safety_max_age", 10);
  sensor_msgs::msg::JointState js;
  js.name = {"j1", "j2", "j3"};
  js.position = {1.0, 2.0, 3.0};
  for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i)
  {
    spin_for(std::chrono::milliseconds(10));
  }
  pub->publish(js);
  spin_for(std::chrono::milliseconds(100));
  const double received = node->now().seconds();
  EXPECT_FALSE(runner.update_safety(0.0, received).has_value());
  EXPECT_EQ(runner.update_safety(0.0, received + 0.5), FaultReaction::SAFE);
}

using policy_framework_msgs::msg::SafetyStatusArray;

class SafetyStatusTest : public RunnerSafetyTest
{
protected:
  void subscribe()
  {
    sub = helper->create_subscription<SafetyStatusArray>(
      "/runner/safety_status", rclcpp::QoS(1).transient_local(),
      [this](SafetyStatusArray::ConstSharedPtr m) { received.push_back(*m); });
  }
  // Several cycles, as a host runs them: a change held back while the previous message was
  // still being published goes out on a later one.
  void update(double observation_stamp, double now)
  {
    for (int i = 0; i < 5; ++i)
    {
      runner.update_safety(observation_stamp, now);
      spin_for(std::chrono::milliseconds(20));
    }
  }
  // The last message; empty (no reaction, no statuses) while none was received.
  const SafetyStatusArray & back()
  {
    static const SafetyStatusArray none;
    return received.empty() ? none : received.back();
  }
  // (name, reaction) of the statuses of the last message.
  std::vector<std::pair<std::string, std::string>> last()
  {
    std::vector<std::pair<std::string, std::string>> out;
    if (received.empty())
    {
      return out;
    }
    for (const auto & s : back().statuses)
    {
      out.emplace_back(s.name, s.reaction);
    }
    return out;
  }
  using Statuses = std::vector<std::pair<std::string, std::string>>;

  rclcpp::Subscription<SafetyStatusArray>::SharedPtr sub;
  std::vector<SafetyStatusArray> received;
};

TEST_F(SafetyStatusTest, ListsEveryFailingCheckAndKeepsTheCauseOfAStopUntilRestarted)
{
  configure(safety_params("/runner_status_list", "neutral_commands", "safe"));
  subscribe();
  update(0.0, 1.0);
  ASSERT_FALSE(received.empty());  // the initial state, every check passing
  EXPECT_EQ(back().reaction, "");
  EXPECT_EQ(last(), Statuses{});
  EXPECT_EQ(back().active_policy, "walk");

  set("j1/temperature", 85.0);
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "neutral_commands");
  EXPECT_EQ(last(), (Statuses{{"hot", "neutral_commands"}}));
  ASSERT_EQ(back().statuses.size(), 1u);
  EXPECT_NE(back().statuses[0].reason.find("temperature"), std::string::npos);

  set("j2/error_code", 3.0);  // both fail
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "safe");
  EXPECT_EQ(last(), (Statuses{{"hot", "neutral_commands"}, {"errors", "safe"}}));

  set("j1/temperature", 70.0);
  set("j2/error_code", 0.0);
  update(0.0, 1.0);
  // The neutral one leaves, the cause of the latched stop stays.
  EXPECT_EQ(back().reaction, "safe");
  EXPECT_EQ(last(), (Statuses{{"errors", "safe"}}));

  runner.restart();
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "");
  EXPECT_EQ(last(), Statuses{});
}

TEST_F(SafetyStatusTest, ListsALoggedCheckWhileItFails)
{
  configure(safety_params("/runner_status_log", "log", "error"));
  subscribe();
  update(0.0, 1.0);
  set("j1/temperature", 85.0);
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "log");
  EXPECT_EQ(last(), (Statuses{{"hot", "log"}}));
  set("j1/temperature", 70.0);
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "");
  EXPECT_EQ(last(), Statuses{});
}

TEST_F(SafetyStatusTest, ListsEveryFailingMonitorCheckWithItsOwnReactionAndReason)
{
  configure(two_monitor_checks("/runner_status_monitor_all"));
  subscribe();
  upside_down();
  update(9.7, 10.0);  // both fail
  EXPECT_EQ(back().reaction, "safe");
  EXPECT_EQ(last(), (Statuses{{"tilt", "neutral_commands"}, {"max_input_age", "safe"}}));
  ASSERT_EQ(back().statuses.size(), 2u);
  EXPECT_NE(back().statuses[0].reason.find("tilt"), std::string::npos);
  EXPECT_NE(back().statuses[1].reason.find("old"), std::string::npos);
}

TEST_F(SafetyStatusTest, AMilderCheckFailingWhileAStopIsLatchedIsListedToo)
{
  configure(safety_params("/runner_status_milder", "log", "safe"));
  subscribe();
  set("j1/error_code", 1.0);
  update(0.0, 1.0);
  set("j1/temperature", 85.0);
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "safe");
  EXPECT_EQ(last(), (Statuses{{"hot", "log"}, {"errors", "safe"}}));
}

// Messages logged by the runner while an instance lives, with their severity.
class LogCapture
{
public:
  LogCapture()
  {
    lines().clear();
    previous_ = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(&LogCapture::handler);
  }
  ~LogCapture() { rcutils_logging_set_output_handler(previous_); }
  static std::vector<std::pair<int, std::string>> & lines()
  {
    static std::vector<std::pair<int, std::string>> l;
    return l;
  }
  /// @return How many logged lines contain @p text with the severity @p severity.
  size_t count(int severity, const std::string & text) const
  {
    return static_cast<size_t>(std::count_if(
      lines().begin(), lines().end(), [&](const auto & l)
      { return l.first == severity && l.second.find(text) != std::string::npos; }));
  }

private:
  static void handler(
    const rcutils_log_location_t *, int severity, const char *, rcutils_time_point_value_t,
    const char * format, va_list * args)
  {
    char buffer[1024];
    va_list copy;
    va_copy(copy, *args);
    std::vsnprintf(buffer, sizeof(buffer), format, copy);
    va_end(copy);
    lines().emplace_back(severity, buffer);
  }
  rcutils_logging_output_handler_t previous_;
};

TEST_F(RunnerSafetyTest, LogsEveryCheckThatStartsFailingOnce)
{
  configure(safety_params("/runner_log_every", "log", "safe"));
  LogCapture log;
  set("j1/error_code", 1.0);
  runner.update_safety(0.0, 1.0);
  set("j1/temperature", 85.0);  // milder than the latched stop
  runner.update_safety(0.0, 1.0);
  runner.update_safety(0.0, 1.0);  // still failing: not logged again
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_ERROR, "errors: "), 1u);
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_WARN, "hot: "), 1u);
}

TEST_F(RunnerSafetyTest, LogsACheckFailingAgainAfterAReset)
{
  configure(safety_params("/runner_log_reset", "damp", "error"));
  LogCapture log;
  set("j1/temperature", 85.0);
  runner.update_safety(0.0, 1.0);
  request_reset();
  ASSERT_TRUE(runner.apply_safety_reset());
  runner.update_safety(0.0, 1.0);  // still failing: latched again, and said so
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_ERROR, "hot: "), 2u);
}

TEST_F(SafetyStatusTest, NamesEveryJointOutsideItsLimitsAndFollowsWhichOnes)
{
  auto params = runner_params("/runner_status_joints");
  params.push_back({"safety.joint_position_limits", true});
  params.push_back({"safety.joint_position_on_fault", "neutral_commands"});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  subscribe();
  LogCapture log;
  set("j1/position", 4.0);  // limits [-3.2, 3.2]
  set("j2/position", 0.0);
  update(0.0, 1.0);
  ASSERT_EQ(last(), (Statuses{{"joint_position_limits", "neutral_commands"}}));
  EXPECT_NE(back().statuses[0].reason.find("j1"), std::string::npos);
  EXPECT_EQ(back().statuses[0].reason.find("j2"), std::string::npos);

  set("j2/position", -4.0);  // a second joint: the reason names both, logged and published
  update(0.0, 1.0);
  ASSERT_EQ(back().statuses.size(), 1u);
  EXPECT_NE(back().statuses[0].reason.find("j1"), std::string::npos);
  EXPECT_NE(back().statuses[0].reason.find("j2"), std::string::npos);
  EXPECT_EQ(log.count(RCUTILS_LOG_SEVERITY_WARN, "j2"), 1u);

  const auto published = received.size();
  set("j2/position", -4.1);  // only a value changes: nothing new
  update(0.0, 1.0);
  EXPECT_EQ(received.size(), published);
}

TEST_F(SafetyStatusTest, ASafetyResetClearsTheCauseOfAStopOnceItsCheckPasses)
{
  configure(safety_params("/runner_status_reset", "damp", "error"));
  subscribe();
  set("j1/temperature", 85.0);
  update(0.0, 1.0);
  EXPECT_EQ(last(), (Statuses{{"hot", "damp"}}));
  set("j1/temperature", 70.0);
  update(0.0, 1.0);
  EXPECT_EQ(last(), (Statuses{{"hot", "damp"}}));  // latched
  request_reset();
  EXPECT_TRUE(runner.apply_safety_reset());
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "");
  EXPECT_EQ(last(), Statuses{});
}

TEST_F(SafetyStatusTest, PublishesOnChangesOnlyAlsoWhenTheReasonTextChanges)
{
  auto params = runner_params("/runner_status_changes");
  params.push_back({"safety.max_input_age", 0.2});
  params.push_back({"safety.input_age_on_fault", "safe"});
  configure(params);
  subscribe();
  update(9.9, 10.0);
  ASSERT_FALSE(received.empty());  // the initial state
  const auto before = received.size();
  // The input gets older every cycle: the reason changes, the fault does not.
  for (int i = 0; i < 20; ++i)
  {
    runner.update_safety(9.7 - 0.01 * i, 10.0);
    spin_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(received.size(), before + 1);
  EXPECT_EQ(last(), (Statuses{{"max_input_age", "safe"}}));
}

TEST_F(SafetyStatusTest, ListsAPolicyFailure)
{
  configure(runner_params("/runner_status_host"));
  subscribe();
  update(0.0, 1.0);
  ASSERT_FALSE(received.empty());  // the initial state
  runner.finish_step(PolicyPipeline::Status::ERROR, 1.0);
  update(0.0, 1.0);
  EXPECT_EQ(back().reaction, "error");
  EXPECT_EQ(last(), (Statuses{{"policy_failure", "error"}}));
  ASSERT_EQ(back().statuses.size(), 1u);
  EXPECT_EQ(back().statuses[0].reason.rfind("The policy step failed", 0), 0u)
    << back().statuses[0].reason;
}

// walk runs every step; jump (max_steps 1) runs one step after a switch, then walk again.
class PerPolicySafetyTest : public RunnerSafetyTest
{
protected:
  void configure_with(std::vector<rclcpp::Parameter> extra, const StringArray & jump_disables)
  {
    auto params = runner_params("/runner_per_policy");
    params.push_back({"jump.disabled_safety_checks", jump_disables});
    params.insert(params.end(), extra.begin(), extra.end());
    configure(params);
    runner.restart();  // as the host does when activated
    for (const auto * n : {"j1/position", "j2/position", "j3/position"})
    {
      set(n, 0.0);
    }
  }
  void step_into(const std::string & policy)
  {
    std::string msg;
    ASSERT_TRUE(runner.request_switch(policy, msg)) << msg;
    ASSERT_EQ(runner.step(), PolicyPipeline::Status::OK);
    ASSERT_EQ(runner.pipeline().active_policy(), policy);
  }
};

TEST_F(PerPolicySafetyTest, ACheckDisabledByTheActivePolicyIsSkipped)
{
  configure_with(
    {{"safety_checks", StringArray{"hot"}},
     {"hot.type", "policy_framework/StateBoundsCheck"},
     {"hot.prefixes", StringArray{"j1"}},
     {"hot.interfaces", StringArray{"temperature"}},
     {"hot.temperature.max", 80.0},
     {"hot.on_fault", "neutral_commands"}},
    {"hot"});
  set("j1/temperature", 85.0);
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);  // walk
  step_into("jump");
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  ASSERT_EQ(runner.step(), PolicyPipeline::Status::OK);  // back to walk
  ASSERT_EQ(runner.pipeline().active_policy(), "walk");
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::NEUTRAL_COMMANDS);
}

TEST_F(PerPolicySafetyTest, AReenabledCheckStartsAfresh)
{
  // Without a reset, the JumpCheck would compare with its value from before the jump.
  configure_with(
    {{"safety_checks", StringArray{"glitch"}},
     {"glitch.type", "policy_framework/JumpCheck"},
     {"glitch.prefixes", StringArray{"j1"}},
     {"glitch.interfaces", StringArray{"position"}},
     {"glitch.position.max_delta", 0.5},
     {"glitch.on_fault", "hold"}},
    {"glitch"});
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());  // walk, j1 at 0
  step_into("jump");
  set("j1/position", 3.0);
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  ASSERT_EQ(runner.step(), PolicyPipeline::Status::OK);  // back to walk
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  set("j1/position", 4.0);  // a real jump is still caught
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::HOLD);
}

TEST_F(PerPolicySafetyTest, AMonitorCheckCanBeDisabledAndALatchedFaultRefusesASwitch)
{
  configure_with(
    {{"safety.max_tilt", 0.5}, {"safety.imu", "imu"}, {"safety.tilt_on_fault", "hold"}}, {"tilt"});
  step_into("jump");
  upside_down();
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());
  ASSERT_EQ(runner.step(), PolicyPipeline::Status::OK);  // back to walk
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::HOLD);
  // A policy disabling the check cannot be switched into to escape the latched fault.
  std::string msg;
  EXPECT_FALSE(runner.request_switch("jump", msg));
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::HOLD);  // latched
}

TEST_F(PerPolicySafetyTest, RejectsAnUnknownCheckName)
{
  EXPECT_ANY_THROW(configure_with({}, {"nope"}));
}

TEST_F(PerPolicySafetyTest, RejectsAPluginCheckNamedLikeAMonitorCheck)
{
  EXPECT_ANY_THROW(configure_with(
    {{"safety_checks", StringArray{"tilt"}},
     {"tilt.type", "policy_framework/JumpCheck"},
     {"tilt.prefixes", StringArray{"j1"}},
     {"tilt.interfaces", StringArray{"position"}},
     {"tilt.position.max_delta", 0.5}},
    {}));
}

TEST_F(RunnerSafetyTest, AMockSafetyCheckInjectsAFaultOnRequest)
{
  auto params = runner_params("/runner_mock_js");
  params.push_back({"safety_checks", StringArray{"mock"}});
  params.push_back({"mock.type", "policy_framework/MockSafetyCheck"});
  params.push_back({"mock.topic", "/runner_mock_fault"});
  params.push_back({"mock.on_fault", "hold"});
  params.push_back({"mock.reactions", StringArray{"damp"}});
  configure(params);
  const auto reactions = runner.fault_reactions();
  EXPECT_NE(std::find(reactions.begin(), reactions.end(), FaultReaction::DAMP), reactions.end());
  EXPECT_FALSE(runner.update_safety(0.0, 1.0).has_value());

  auto pub =
    helper->create_publisher<policy_framework_msgs::msg::MockFault>("/runner_mock_fault", 10);
  for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i)
  {
    spin_for(std::chrono::milliseconds(10));
  }
  policy_framework_msgs::msg::MockFault msg;
  msg.fault = true;
  pub->publish(msg);
  spin_for(std::chrono::milliseconds(100));
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::HOLD);  // its on_fault
  msg.reaction = "damp";
  pub->publish(msg);
  spin_for(std::chrono::milliseconds(100));
  EXPECT_EQ(runner.update_safety(0.0, 1.0), FaultReaction::DAMP);  // escalates
}

TEST_F(RunnerSafetyTest, ASourceWithoutMaxAgeIsNotChecked)
{
  configure(runner_params("/runner_safety_no_max_age"));
  auto pub =
    helper->create_publisher<sensor_msgs::msg::JointState>("/runner_safety_no_max_age", 10);
  sensor_msgs::msg::JointState js;
  js.name = {"j1"};
  js.position = {1.0};
  for (int i = 0; i < 100 && pub->get_subscription_count() == 0; ++i)
  {
    spin_for(std::chrono::milliseconds(10));
  }
  pub->publish(js);
  spin_for(std::chrono::milliseconds(100));
  EXPECT_FALSE(runner.update_safety(0.0, node->now().seconds() + 100.0).has_value());
}

TEST_F(RunnerSafetyTest, JointPositionLimitsNeedARobotDescription)
{
  auto params = runner_params("/runner_safety_limits");
  params.push_back({"safety.joint_position_limits", true});
  EXPECT_ANY_THROW(configure(params));
}

TEST_F(RunnerSafetyTest, JointPositionLimitsMustCoverAJoint)
{
  // Effort-only commands: no <joint>/position command, so the check would cover nothing.
  auto params = runner_params("/runner_safety_limits_none");
  params.push_back({"safety.joint_position_limits", true});
  params.push_back({"walk.output_entries", StringArray{"j1/effort", "j2/effort"}});
  params.push_back({"jump.output_entries", StringArray{"j1/effort", "j2/effort"}});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  EXPECT_THROW(configure(params, urdf.str()), std::runtime_error);
}

TEST_F(RunnerSafetyTest, RejectsAnUnknownReactionName)
{
  EXPECT_ANY_THROW(configure(safety_params("/runner_safety_unknown", "explode", "error")));
}

TEST_F(PolicyRunnerTest, SetsNeutralCommandsInTheStateUntilRestarted)
{
  configure(runner_params("/runner_js_neutral"));
  const auto i = runner.state().find(policy_framework::kNeutralCommandsEntry);
  ASSERT_TRUE(i.has_value());  // registered for the plugins, but provided by the runner itself
  EXPECT_TRUE(runner.unprovided_state().empty());
  runner.state().set(*i, 1.0, 1.0);  // as update_safety() does on a neutral_commands fault
  runner.restart();
  EXPECT_DOUBLE_EQ(runner.state().get(*i), 0.0);
}

TEST_F(PolicyRunnerTest, BuildsTheKinematicsWithoutTheExcludedJoints)
{
  auto params = runner_params("/runner_js3_excluded");
  params.push_back({"kinematics.enabled", true});
  params.push_back({"kinematics.excluded_joints", StringArray{"j3"}});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  auto kin = runner.kinematics();
  ASSERT_NE(kin, nullptr);
  auto names = kin->joint_names();
  std::sort(names.begin(), names.end());
  EXPECT_EQ(names, (StringArray{"j1", "j2"}));
}

TEST_F(PolicyRunnerTest, BuildsTheKinematicsWithMimicJointsFollowingTheirJoint)
{
  auto params = runner_params("/runner_js_mimic");
  params.push_back({"kinematics.enabled", true});
  params.push_back({"kinematics.use_mimic", true});
  std::ifstream f(MIMIC_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  auto kin = runner.kinematics();
  ASSERT_NE(kin, nullptr);
  auto names = kin->joint_names();
  std::sort(names.begin(), names.end());
  EXPECT_EQ(names, (StringArray{"j1", "j2"}));
  // The mimic joint follows j1: no state entry of its own.
  for (const auto & n : runner.state().names())
  {
    EXPECT_EQ(n.rfind("jm/", 0), std::string::npos);
  }
}

TEST_F(PolicyRunnerTest, UpdatesTheKinematicsOnceEveryJointWasReceived)
{
  auto params = runner_params("/runner_js3");
  params.push_back({"kinematics.enabled", true});
  params.push_back({"kinematics.joints", StringArray{"j1", "j2"}});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  auto kin = runner.kinematics();
  ASSERT_NE(kin, nullptr);
  const auto imu = kin->frame("imu_link");

  auto & state = runner.state();
  for (const auto * j : {"j1/position", "j2/position", "j1/velocity"})
  {
    state.set(state.index(j), 0.0, 2.0);
  }
  runner.update_kinematics();
  EXPECT_FALSE(kin->ready());  // j2/velocity missing
  state.set(state.index("j2/velocity"), 0.0, 3.0);
  runner.update_kinematics();
  ASSERT_TRUE(kin->ready());
  EXPECT_DOUBLE_EQ(kin->stamp(), 2.0);  // oldest input
  EXPECT_NEAR(kin->transform(imu).translation().x(), 1.0, 1e-9);
}

TEST_F(PolicyRunnerTest, PoliciesShareTheHostKinematicsWhenTheyStepInItsThread)
{
  auto params = runner_params("/runner_js5");
  params.push_back({"kinematics.enabled", true});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  EXPECT_EQ(runner.policy_kinematics(), runner.kinematics());
}

TEST_F(PolicyRunnerTest, PolicyKinematicsFollowsTheStateOfItsStepInAnotherThread)
{
  step_in_other_thread = true;
  auto params = runner_params("/runner_js6");
  params.push_back({"kinematics.enabled", true});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  const auto host = runner.kinematics();
  const auto policy = runner.policy_kinematics();
  ASSERT_NE(policy, nullptr);
  ASSERT_NE(policy, host);
  const auto imu = host->frame("imu_link");

  // The snapshot handed to the step: every joint at zero.
  auto & state = runner.state();
  for (const auto & n : state.names())
  {
    state.set(state.index(n), 0.0, 1.0);
  }
  auto snapshot = state;
  auto commands = runner.commands();
  // Meanwhile the control loop moves on: j1 turned by 90 degrees.
  state.set(state.index("j1/position"), M_PI / 2.0, 2.0);
  runner.update_kinematics();
  EXPECT_FALSE(policy->ready());  // only updated by the step

  ASSERT_EQ(runner.step(snapshot, commands), policy_framework::PolicyPipeline::Status::OK);
  EXPECT_NEAR(policy->transform(imu).translation().x(), 1.0, 1e-9);  // the snapshot
  EXPECT_DOUBLE_EQ(policy->stamp(), 1.0);
  EXPECT_NEAR(host->transform(imu).translation().x(), 0.0, 1e-9);  // the latest state
  EXPECT_NEAR(host->transform(imu).translation().y(), 1.0, 1e-9);
}

TEST_F(PolicyRunnerTest, TheJointPositionOffsetIsRemovedFromBothKinematics)
{
  step_in_other_thread = true;
  auto params = runner_params("/runner_js_offset");
  params.push_back({"kinematics.enabled", true});
  params.push_back({"joint_position_offset.j1", M_PI / 2.0});
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  configure(params, urdf.str());
  auto & state = runner.state();
  for (const auto & n : state.names())
  {
    state.set(state.index(n), 0.0, 1.0);
  }
  state.set(state.index("j1/position"), M_PI / 2.0, 1.0);  // at zero, read by a wrong encoder zero
  runner.update_kinematics();
  ASSERT_EQ(runner.step(state, runner.commands()), policy_framework::PolicyPipeline::Status::OK);
  for (const auto & kin : {runner.kinematics(), runner.policy_kinematics()})
  {
    ASSERT_TRUE(kin->ready());
    const auto imu = kin->transform(kin->frame("imu_link")).translation();
    EXPECT_NEAR(imu.x(), 1.0, 1e-9);
    EXPECT_NEAR(imu.y(), 0.0, 1e-9);
  }
  // The state keeps the reading: the PD feedback has the same error as its reference.
  EXPECT_DOUBLE_EQ(state.get(state.index("j1/position")), M_PI / 2.0);
}

TEST_F(PolicyRunnerTest, RejectsAJointPositionOffsetOfAnUnknownJoint)
{
  auto params = runner_params("/runner_js_offset_typo");
  params.push_back({"joint_position_offset.typo", 0.1});
  EXPECT_THROW(configure(params), std::runtime_error);
}

TEST_F(PolicyRunnerTest, RejectsAJointPositionOffsetThatIsNotFinite)
{
  auto params = runner_params("/runner_js_offset_nan");
  params.push_back({"joint_position_offset.j1", std::nan("")});
  EXPECT_THROW(configure(params), std::runtime_error);  // also without the kinematics
}

TEST_F(PolicyRunnerTest, HasNoKinematicsByDefault)
{
  configure(runner_params("/runner_js4"));
  EXPECT_EQ(runner.kinematics(), nullptr);
}

TEST(PolicyRunner, ConfigureFailsWithoutPolicies)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("empty_runner");
  PolicyRunner runner;
  EXPECT_THROW(runner.configure(node), std::runtime_error);
}

TEST(PolicyRunner, ConfigureRejectsInvalidPolicyParameters)
{
  auto params = runner_params("/unused_js");
  params.push_back({"jump.max_steps", -1});  // overrides the earlier value
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("runner_invalid", opts);
  policy_framework::PolicyRunner runner;
  EXPECT_ANY_THROW(runner.configure(node));
}

TEST(PolicyRunner, ConfigureRequiresTheStagesOfEveryPolicy)
{
  auto params = runner_params("/unused_js");
  params.erase(params.begin() + 4);  // walk.preprocessor
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(params);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("runner_missing", opts);
  policy_framework::PolicyRunner runner;
  EXPECT_ANY_THROW(runner.configure(node));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
