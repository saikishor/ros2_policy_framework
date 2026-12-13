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
#include <fstream>
#include <future>
#include <memory>
#include <shared_mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "pal_statistics/pal_statistics_macros.hpp"
#include "pal_statistics_msgs/msg/statistics_names.hpp"
#include "policy_framework/core/kinematics.hpp"
#include "policy_framework/hosts/policy_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using controller_interface::interface_configuration_type;
using hardware_interface::CommandInterface;
using hardware_interface::InterfaceDescription;
using hardware_interface::InterfaceInfo;
using hardware_interface::StateInterface;
using lifecycle_msgs::msg::State;
using StringArray = std::vector<std::string>;

namespace
{

InterfaceDescription describe(const std::string & full_name)
{
  const auto slash = full_name.rfind('/');
  InterfaceInfo info;
  info.name = full_name.substr(slash + 1);
  info.data_type = "double";
  info.initial_value = "0.0";
  return InterfaceDescription(full_name.substr(0, slash), info);
}

class PolicyControllerTest : public ::testing::Test
{
protected:
  void init(
    std::vector<rclcpp::Parameter> extra = {}, unsigned int update_rate = 50,
    const std::string & robot_description = "")
  {
    std::vector<rclcpp::Parameter> params = {
      {"policies", StringArray{"walk"}},
      {"walk.preprocessor", "policy_framework/ConcatPreprocessor"},
      {"walk.input_entries", StringArray{"j1/position", "j2/position", "j3/position"}},
      {"walk.model_path", std::string(TEST_MODELS_DIR) + "/affine.onnx"},
      {"walk.postprocessor", "policy_framework/SplitPostprocessor"},
      {"walk.output_entries", StringArray{"j1/position", "j2/position"}},
    };
    if (with_reference_executor)
    {
      params.push_back({"executors", StringArray{"ref"}});
      params.push_back({"ref.type", "policy_framework/ReferenceInterfaceExecutor"});
      params.push_back({"ref.prefix", "pid"});
    }
    params.insert(params.end(), extra.begin(), extra.end());
    controller_interface::ControllerInterfaceParams p;
    p.controller_name = "policy_controller";
    p.update_rate = update_rate;
    p.controller_manager_update_rate = update_rate;
    p.node_options.parameter_overrides(params);
    p.robot_description = robot_description;
    ASSERT_EQ(controller.init(p), controller_interface::return_type::OK);
  }

  /// Create interfaces for the controller's requested names and loan them to it.
  void assign()
  {
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    for (const auto & n : controller.state_interface_configuration().names)
    {
      states.push_back(std::make_shared<StateInterface>(describe(n)));
      loaned_states.emplace_back(states.back());
    }
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    for (const auto & n : controller.command_interface_configuration().names)
    {
      commands.push_back(std::make_shared<CommandInterface>(describe(n)));
      loaned_commands.emplace_back(commands.back(), nullptr);
    }
    controller.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
  }

  void set_state(const std::string & name, double v)
  {
    for (auto & s : states)
    {
      if (s->get_name() == name)
      {
        ASSERT_TRUE(s->set_value(v));
      }
    }
  }

  double command(const std::string & name)
  {
    for (auto & c : commands)
    {
      if (c->get_name() == name)
      {
        return c->get_optional().value();
      }
    }
    ADD_FAILURE() << "no command interface " << name;
    return 0.0;
  }

  controller_interface::return_type update()
  {
    return controller.update(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 20000000));
  }

  bool with_reference_executor = true;
  policy_framework::PolicyController controller;
  std::vector<StateInterface::SharedPtr> states;
  std::vector<CommandInterface::SharedPtr> commands;
};

}  // namespace

TEST_F(PolicyControllerTest, ClaimsUnprovidedInputsAsStateInterfacesAndCommandsWithPrefix)
{
  init();
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  const auto state_cfg = controller.state_interface_configuration();
  EXPECT_EQ(state_cfg.type, interface_configuration_type::INDIVIDUAL);
  EXPECT_EQ(state_cfg.names, (StringArray{"j1/position", "j2/position", "j3/position"}));
  const auto cmd_cfg = controller.command_interface_configuration();
  EXPECT_EQ(cmd_cfg.names, (StringArray{"pid/j1/position", "pid/j2/position"}));
}

TEST_F(PolicyControllerTest, CleanupReleasesWhatConfigureLoaded)
{
  init({}, 50);
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  const auto node = controller.get_node();
  const auto has_switch_service = [&node]()
  {
    const auto services = node->get_service_names_and_types_by_node("policy_controller", "/");
    return services.count("/policy_controller/switch_policy") > 0;
  };
  ASSERT_TRUE(has_switch_service());
  ASSERT_EQ(node->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_TRUE(controller.command_interface_configuration().names.empty());
  EXPECT_TRUE(controller.state_interface_configuration().names.empty());
  EXPECT_FALSE(has_switch_service());  // the runner and its services are gone
  // And it configures again.
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PolicyControllerTest, ClaimsTheKinematicsInputsFromTheRobotDescription)
{
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  init({{"kinematics.enabled", true}}, 50, urdf.str());
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  auto names = controller.state_interface_configuration().names;
  std::sort(names.begin(), names.end());
  EXPECT_EQ(
    names,
    (StringArray{
      "j1/position", "j1/velocity", "j2/position", "j2/velocity", "j3/position", "j3/velocity"}));
}

TEST_F(PolicyControllerTest, KinematicsIsUpdatedOnEveryUpdateNotOnlyPolicySteps)
{
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  init({{"kinematics.enabled", true}, {"policy_rate", 50.0}}, 100, urdf.str());
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  const auto kin = controller.kinematics();
  ASSERT_NE(kin, nullptr);
  const auto link1 = kin->frame("link1");
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // policy step
  ASSERT_TRUE(kin->ready());
  EXPECT_TRUE(kin->transform(link1).linear().isIdentity(1e-12));

  set_state("j1/position", M_PI / 2);
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // no policy step
  EXPECT_TRUE(kin->transform(link1).linear().isApprox(
    Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix()));
}

TEST_F(PolicyControllerTest, ClaimsTheSafetyEntryAsAStateInterface)
{
  init({{"safety_entry", "rl_safety_controller/safe"}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  const auto names = controller.state_interface_configuration().names;
  EXPECT_NE(std::find(names.begin(), names.end(), "rl_safety_controller/safe"), names.end());
}

TEST_F(PolicyControllerTest, InputsProvidedByTopicSourcesAreNotClaimed)
{
  init(
    {{"sources", StringArray{"js"}},
     {"js.type", "policy_framework/JointStateSource"},
     {"js.joints", StringArray{"j3"}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    controller.state_interface_configuration().names, (StringArray{"j1/position", "j2/position"}));
}

TEST_F(PolicyControllerTest, RemappedStateEntryIsReadFromItsStateInterface)
{
  init({{"state_interface_remap", StringArray{"j1/position:=j1/absolute_position"}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    controller.state_interface_configuration().names,
    (StringArray{"j1/absolute_position", "j2/position", "j3/position"}));
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/absolute_position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);

  ASSERT_EQ(update(), controller_interface::return_type::OK);
  // As in UpdateRunsPolicyFromStateToCommandInterfaces: j1/position is the absolute value.
  EXPECT_DOUBLE_EQ(command("pid/j1/position"), 4.5);
  EXPECT_DOUBLE_EQ(command("pid/j2/position"), 6.5);
}

TEST_F(PolicyControllerTest, InvalidStateInterfaceRemapIsRejected)
{
  for (const auto * remap :
       {"j1/position=j1/absolute_position",    // not ':='
        "j1/position:=",                       // no interface
        ":=j1/absolute_position",              // no entry
        "j9/position:=j9/absolute_position"})  // not a state entry
  {
    init({{"state_interface_remap", StringArray{remap}}});
    EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED) << remap;
    controller.get_node()->shutdown();
  }
}

/// j1/position and j1/absolute_position both read the absolute encoder; the encoder check
/// compares it with the incremental one, read as j1/incremental_position.
std::vector<rclcpp::Parameter> shared_interface_params(const StringArray & allowed)
{
  return {
    {"state_interface_remap",
     StringArray{"j1/position:=j1/absolute_position", "j1/incremental_position:=j1/position"}},
    {"allowed_shared_state_interfaces", allowed},
    {"safety_checks", StringArray{"homing"}},
    {"homing.type", "policy_framework/EncoderMismatchCheck"},
    {"homing.joints", StringArray{"j1"}},
    {"homing.position_interface", "incremental_position"},
    {"homing.tolerance", 0.1},
    {"homing.on_fault", "error"}};
}

TEST_F(PolicyControllerTest, AStateInterfaceFeedingSeveralEntriesIsRefusedUnlessAllowed)
{
  init(shared_interface_params({}));
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, AllowedSharedStateInterfacesMustBeTheSharedOnes)
{
  for (const auto & allowed :
       {StringArray{"j2/position"},                           // j1/absolute_position not listed
        StringArray{"j1/absolute_position", "j2/position"}})  // j2/position is not shared
  {
    init(shared_interface_params(allowed));
    EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED) << allowed.back();
    controller.get_node()->shutdown();
  }
}

TEST_F(PolicyControllerTest, AnAllowedStateInterfaceCanFeedSeveralEntries)
{
  init(shared_interface_params({"j1/absolute_position"}));
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  auto names = controller.state_interface_configuration().names;
  std::sort(names.begin(), names.end());
  EXPECT_EQ(
    names, (StringArray{"j1/absolute_position", "j1/position", "j2/position", "j3/position"}));
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/absolute_position", 1.0);
  set_state("j1/position", 1.05);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("pid/j1/position"), 4.5);  // the policy saw j1 at 1.0

  set_state("j1/position", 1.5);  // the incremental encoder slipped
  EXPECT_EQ(update(), controller_interface::return_type::ERROR);
}

TEST_F(PolicyControllerTest, AllowingSharedStateInterfacesLeavesTheirUseToTheUser)
{
  // The encoder check compares the absolute encoder with itself: refused by default, accepted
  // (with a warning) once the user allows shared state interfaces.
  for (const bool allow : {false, true})
  {
    const auto allowed = allow ? StringArray{"j1/absolute_position"} : StringArray{};
    init(
      {{"state_interface_remap", StringArray{"j1/position:=j1/absolute_position"}},
       {"allowed_shared_state_interfaces", allowed},
       {"safety_checks", StringArray{"homing"}},
       {"homing.type", "policy_framework/EncoderMismatchCheck"},
       {"homing.joints", StringArray{"j1"}},  // position_interface left at position
       {"homing.tolerance", 0.1},
       {"homing.on_fault", "error"}});
    EXPECT_EQ(
      controller.configure().id(),
      allow ? State::PRIMARY_STATE_INACTIVE : State::PRIMARY_STATE_UNCONFIGURED)
      << allow;
    controller.get_node()->shutdown();
  }
}

TEST_F(PolicyControllerTest, UpdateRunsPolicyFromStateToCommandInterfaces)
{
  init();
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);

  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("pid/j1/position"), 4.5);
  EXPECT_DOUBLE_EQ(command("pid/j2/position"), 6.5);
}

TEST_F(PolicyControllerTest, CommandsRampFromTheMeasuredPositionsOnEveryUpdate)
{
  init({{"walk.transition_time", 0.1}, {"policy_rate", 25.0}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);

  // 20 ms updates, a policy step every other one: the ramp advances on every update.
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_NEAR(command("pid/j1/position"), 1.0 + 0.2 * (4.5 - 1.0), 1e-9);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_NEAR(command("pid/j1/position"), 1.0 + 0.4 * (4.5 - 1.0), 1e-9);
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_EQ(update(), controller_interface::return_type::OK);
  }
  EXPECT_NEAR(command("pid/j1/position"), 4.5, 1e-9);
  EXPECT_NEAR(command("pid/j2/position"), 6.5, 1e-9);

  // A new activation ramps again.
  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_NEAR(command("pid/j1/position"), 1.0 + 0.2 * (4.5 - 1.0), 1e-9);
}

TEST_F(PolicyControllerTest, MeasuresThePolicyStepAndTheAgeOfItsObservation)
{
  init();
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_DOUBLE_EQ(controller.timing().step_time_us, 0.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  const auto & t = controller.timing();
  EXPECT_GT(t.step_time_us, 0.0);
  EXPECT_GT(t.preprocessor_time_us, 0.0);
  EXPECT_GT(t.inference_time_us, 0.0);
  EXPECT_GT(t.postprocessor_time_us, 0.0);
  // The total also covers the work between the stages (switching, inactive policies).
  EXPECT_LE(t.preprocessor_time_us + t.inference_time_us + t.postprocessor_time_us, t.step_time_us);
  // State interfaces are stamped with the update that read them: no age when synchronous.
  EXPECT_DOUBLE_EQ(controller.timing().observation_age_ms, 0.0);
}

TEST_F(PolicyControllerTest, MeasuresEveryItemOfTheUpdate)
{
  init();
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_DOUBLE_EQ(controller.update_timing().update_time_us, 0.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  const auto & u = controller.update_timing();
  EXPECT_GT(u.state_read_time_us, 0.0);
  EXPECT_GT(u.read_sources_time_us, 0.0);
  EXPECT_GT(u.kinematics_time_us, 0.0);
  EXPECT_GT(u.safety_time_us, 0.0);
  EXPECT_GT(u.executors_time_us, 0.0);
  // Synchronous: the policy step is one of the items of the update.
  EXPECT_LE(
    u.state_read_time_us + u.read_sources_time_us + u.kinematics_time_us + u.safety_time_us +
      controller.timing().step_time_us + u.executors_time_us,
    u.update_time_us);
}

TEST_F(PolicyControllerTest, PublishesItsIntrospectionOnItsOwnTopic)
{
  init();
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  auto listener = std::make_shared<rclcpp::Node>("introspection_listener");
  std::vector<std::string> names;
  auto sub = listener->create_subscription<pal_statistics_msgs::msg::StatisticsNames>(
    "/policy_controller/introspection_data/names", rclcpp::QoS(1).reliable().transient_local(),
    [&](const pal_statistics_msgs::msg::StatisticsNames & msg) { names = msg.names; });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (names.empty() && std::chrono::steady_clock::now() < deadline)
  {
    ASSERT_EQ(update(), controller_interface::return_type::OK);
    rclcpp::spin_some(listener);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  // Local to the controller: no `<controller>.` prefix as in ros2_control's shared topic.
  for (const auto & expected : StringArray{
         "step_time_us", "preprocessor_time_us", "inference_time_us", "postprocessor_time_us",
         "observation_age_ms", "input_age_ms.walk.j1/position", "update_time_us",
         "state_read_time_us", "read_sources_time_us", "kinematics_time_us", "safety_time_us",
         "executors_time_us"})
  {
    EXPECT_NE(std::find(names.begin(), names.end(), expected), names.end()) << expected;
  }
}

TEST(PolicyControllerIntrospection, RegistryIsKeyedByTopicAndDeletedWithTheController)
{
  const std::string key = "/introspected_controller/introspection_data";
  {
    policy_framework::PolicyController controller;
    controller_interface::ControllerInterfaceParams p;
    p.controller_name = "introspected_controller";
    p.update_rate = 50;
    p.controller_manager_update_rate = 50;
    ASSERT_EQ(controller.init(p), controller_interface::return_type::OK);
    EXPECT_NE(pal_statistics::getRegistry(key), nullptr);
  }
  // Left in pal_statistics' global map, its publisher thread would read the freed controller.
  EXPECT_EQ(pal_statistics::getRegistry(key), nullptr);
}

TEST_F(PolicyControllerTest, WithoutExecutorsNoCommandInterfaceIsClaimed)
{
  with_reference_executor = false;
  init();
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(controller.command_interface_configuration().type, interface_configuration_type::NONE);
}

TEST_F(PolicyControllerTest, PdEffortExecutorComputesEffortAndZeroesItOnDeactivation)
{
  with_reference_executor = false;
  init(
    {{"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{1.0, 1.0}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(
    controller.state_interface_configuration().names,
    (StringArray{"j1/position", "j2/position", "j3/position", "j1/velocity", "j2/velocity"}));
  EXPECT_EQ(
    controller.command_interface_configuration().names, (StringArray{"j1/effort", "j2/effort"}));
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  set_state("j1/velocity", 0.5);

  ASSERT_EQ(update(), controller_interface::return_type::OK);
  // References 4.5 and 6.5 (see UpdateRunsPolicyFromStateToCommandInterfaces).
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0) + 1.0 * (0.0 - 0.5));
  EXPECT_DOUBLE_EQ(command("j2/effort"), 10.0 * (6.5 - 2.0));

  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);
  EXPECT_DOUBLE_EQ(command("j2/effort"), 0.0);
}

TEST_F(PolicyControllerTest, ExecutorsHoldTheRobotUntilThePolicyProducesCommands)
{
  with_reference_executor = false;
  init(
    {{"sources", StringArray{"js"}},  // j3 from a topic that never publishes: the policy waits
     {"js.type", "policy_framework/JointStateSource"},
     {"js.joints", StringArray{"j3"}},
     {"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{1.0, 1.0}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);

  set_state("j1/position", 1.2);
  set_state("j1/velocity", 0.5);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (1.0 - 1.2) - 1.0 * 0.5);
  EXPECT_DOUBLE_EQ(command("j2/effort"), 0.0);

  // A new activation holds the position of that moment.
  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/velocity", 0.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);
}

TEST_F(PolicyControllerTest, RefusesToActivateWhileAStateInterfaceIsNaN)
{
  with_reference_executor = false;
  init(
    {{"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{0.0, 0.0}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", std::nan(""));  // e.g. a sensor its driver never wrote
  EXPECT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_INACTIVE);

  set_state("j3/position", 3.0);
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));  // following the policy
}

TEST_F(PolicyControllerTest, WithoutTheActivationCheckWaitsForAStateInterfaceThatIsNaN)
{
  with_reference_executor = false;
  init(
    {{"check_on_activation", false},
     {"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{0.0, 0.0}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", std::nan(""));
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);  // holding, the policy waits

  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));  // following the policy
}
TEST_F(PolicyControllerTest, FailsWhenAStateInterfaceCannotBeReadForTooLong)
{
  with_reference_executor = false;
  init(
    {{"max_failed_reads", 2},
     {"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{0.0, 0.0}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));

  // Another thread (e.g. an asynchronous hardware component) keeps j1/position locked.
  auto & mutex = states.front()->get_mutex();
  std::promise<void> locked, release;
  std::thread writer(
    [&]()
    {
      std::unique_lock<std::shared_mutex> lock(mutex);
      locked.set_value();
      release.get_future().wait();
    });
  locked.get_future().wait();
  EXPECT_EQ(update(), controller_interface::return_type::OK);  // tolerated: previous value kept
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));
  EXPECT_EQ(update(), controller_interface::return_type::ERROR);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);
  release.set_value();
  writer.join();

  EXPECT_EQ(update(), controller_interface::return_type::OK);
}

TEST_F(PolicyControllerTest, PolicyRunsAtPolicyRateAndExecutorsOnEveryUpdate)
{
  with_reference_executor = false;
  init(
    {{"policy_rate", 50.0},
     {"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{0.0, 0.0}}},
    100);
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // policy step: j1 ref 4.5
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));

  set_state("j1/position", 2.0);  // a policy step would move the j1 reference
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // no policy step, PD only
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 2.0));

  ASSERT_EQ(update(), controller_interface::return_type::OK);  // policy step again
  EXPECT_NE(command("j1/effort"), 10.0 * (4.5 - 2.0));
}

TEST_F(PolicyControllerTest, NegativePolicyRateIsRejected)
{
  init({{"policy_rate", -50.0}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, AsyncInferenceKeepsThePdLawInTheUpdateLoop)
{
  with_reference_executor = false;
  init(
    {{"policy_rate", 50.0},
     {"async_inference", true},
     {"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{0.0, 0.0}}},
    100);
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);

  // Triggers the first policy step without waiting for it: nothing to send yet.
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);

  // Once a step finished, its references (j1 4.5) apply from the next update. Polled rather
  // than a fixed sleep: the first inference can be slow on a loaded machine, and a trigger can
  // be skipped (the inference thread holds its lock at that moment), so the first step may be
  // a later one; every step sees the same state until the joint moves below.
  for (int i = 0; i < 200 && command("j1/effort") <= 0.0; ++i)
  {  // 0 until applied
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    ASSERT_EQ(update(), controller_interface::return_type::OK);
  }
  ASSERT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));

  // The PD law runs on every update with the latest state, between the policy steps: a step
  // triggered in this update cannot apply before the next one.
  set_state("j1/position", 2.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 2.0));

  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);
}

TEST_F(PolicyControllerTest, AsyncInferenceRejectsAnInvalidThreadPriority)
{
  init({{"async_inference", true}, {"inference_async_parameters.thread_priority", 100}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, AsyncInferenceIgnoresTheParametersOfIsAsync)
{
  // async_parameters.* belong to ros2_control's is_async thread, not the inference thread.
  init({{"async_inference", true}, {"async_parameters.thread_priority", 100}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PolicyControllerTest, AsyncInferenceRejectsANegativeCpu)
{
  init(
    {{"async_inference", true},
     {"inference_async_parameters.cpu_affinity", std::vector<int64_t>{-1}}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, AsyncInferenceRunsPinnedToACpu)
{
  init(
    {{"async_inference", true},
     {"inference_async_parameters.cpu_affinity", std::vector<int64_t>{0}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PolicyControllerTest, AsyncInferenceAndIsAsyncAreExclusive)
{
  init({{"async_inference", true}, {"is_async", true}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, PolicyRateMustDivideTheUpdateRate)
{
  init({{"policy_rate", 30.0}}, 100);
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, TopicExecutorsAreRejected)
{
  with_reference_executor = false;
  init(
    {{"executors", StringArray{"pub"}}, {"pub.type", "policy_framework/MultiDofCommandExecutor"}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, ExecutorFeedbackMustComeFromStateInterfaces)
{
  with_reference_executor = false;
  init(
    {{"sources", StringArray{"js"}},
     {"js.type", "policy_framework/JointStateSource"},  // provides every joint
     {"executors", StringArray{"pd"}},
     {"pd.type", "policy_framework/PdEffortExecutor"},
     {"pd.stiffness", std::vector<double>{10.0, 10.0}},
     {"pd.damping", std::vector<double>{1.0, 1.0}}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(PolicyControllerTest, TwoExecutorsCannotClaimTheSameInterface)
{
  init(
    {{"executors", StringArray{"ref", "ref2"}},
     {"ref2.type", "policy_framework/ReferenceInterfaceExecutor"},
     {"ref2.prefix", "pid"}});
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

/// A PD controller whose safety check fails while |j1/velocity| > 10, with the reaction @p
/// on_fault.
class ControllerSafetyTest : public PolicyControllerTest
{
protected:
  void init_checked(const std::string & on_fault, std::vector<rclcpp::Parameter> extra = {})
  {
    with_reference_executor = false;
    std::vector<rclcpp::Parameter> params = {
      {"executors", StringArray{"pd"}},
      {"pd.type", "policy_framework/PdEffortExecutor"},
      {"pd.stiffness", std::vector<double>{10.0, 10.0}},
      {"pd.damping", std::vector<double>{0.0, 0.0}},
      {"safety_checks", StringArray{"speed"}},
      {"speed.type", "policy_framework/StateBoundsCheck"},
      {"speed.prefixes", StringArray{"j1"}},
      {"speed.interfaces", StringArray{"velocity"}},
      {"speed.velocity.min", -10.0},
      {"speed.velocity.max", 10.0},
      {"speed.on_fault", on_fault},
    };
    params.insert(params.end(), extra.begin(), extra.end());
    init(params);
  }

  /// Configure, activate and run one normal update at q = (1, 2, 3): references (4.5, 6.5).
  void start()
  {
    ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
    assign();
    ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
    set_state("j1/position", 1.0);
    set_state("j2/position", 2.0);
    set_state("j3/position", 3.0);
    ASSERT_EQ(update(), controller_interface::return_type::OK);
    ASSERT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));  // following the policy
  }

  /// Call ~/reset_safety on the controller's node, as an operator would.
  void reset_safety()
  {
    auto helper = std::make_shared<rclcpp::Node>("reset_client");
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(controller.get_node()->get_node_base_interface());
    exec.add_node(helper);
    auto client = helper->create_client<std_srvs::srv::Trigger>("/policy_controller/reset_safety");
    ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(2)));
    auto future = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    ASSERT_EQ(
      exec.spin_until_future_complete(future, std::chrono::seconds(2)),
      rclcpp::FutureReturnCode::SUCCESS);
    EXPECT_TRUE(future.get()->success) << future.get()->message;
    exec.remove_node(controller.get_node()->get_node_base_interface());
  }
};

TEST_F(ControllerSafetyTest, RefusesToActivateWhileACheckStopsThePolicy)
{
  init_checked("damp", {{"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  set_state("j1/velocity", 20.0);  // already failing: the previous controller keeps the robot
  EXPECT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_INACTIVE);

  set_state("j1/velocity", 0.0);
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));  // following the policy
}

TEST_F(ControllerSafetyTest, TheActivationCheckSeesTheInputSources)
{
  // A check on an entry that only a source provides (e.g. a topic) must see it at activation.
  init_checked(
    "damp", {{"pd.fault_damping.j1", 2.0},
             {"pd.fault_damping.j2", 2.0},
             {"sources", StringArray{"fixed"}},
             {"fixed.type", "policy_framework/ConstantSource"},
             {"fixed.entries", StringArray{"robot/mode"}},
             {"fixed.values", std::vector<double>{5.0}},
             {"safety_checks", StringArray{"speed", "mode"}},
             {"mode.type", "policy_framework/StateBoundsCheck"},
             {"mode.prefixes", StringArray{"robot"}},
             {"mode.interfaces", StringArray{"mode"}},
             {"mode.mode.min", 0.0},
             {"mode.mode.max", 1.0},
             {"mode.on_fault", "damp"}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  EXPECT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(ControllerSafetyTest, WithoutTheActivationCheckAFailingCheckReactsInTheFirstUpdate)
{
  init_checked(
    "damp",
    {{"check_on_activation", false}, {"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  set_state("j1/velocity", 20.0);
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);  // damping
}
TEST_F(ControllerSafetyTest, ACheckThatOnlyLogsDoesNotPreventActivation)
{
  init_checked("log");
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
}

TEST_F(ControllerSafetyTest, AResetFollowsThePolicyAgainWithoutReactivation)
{
  // With max_input_age: the observation of the last step before the fault is old by now, which
  // must not fault again after the reset.
  init_checked(
    "damp", {{"pd.fault_damping.j1", 2.0},
             {"pd.fault_damping.j2", 2.0},
             {"safety.max_input_age", 0.1},
             {"safety.input_age_on_fault", "damp"}});
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);
  set_state("j1/velocity", 1.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 1.0);  // still damping
  reset_safety();
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));  // a fresh step, followed
}

TEST_F(ControllerSafetyTest, AResetWhileTheCheckStillFailsKeepsTheReaction)
{
  init_checked("damp", {{"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}});
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  reset_safety();
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);
}

TEST_F(ControllerSafetyTest, AResetWithAsyncInferenceDropsAStepFromBeforeTheFault)
{
  init_checked(
    "damp",
    {{"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}, {"async_inference", true}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // triggers a step
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);  // damping, the step not collected
  std::this_thread::sleep_for(std::chrono::milliseconds(50));  // the step finished meanwhile
  set_state("j1/velocity", 0.0);
  reset_safety();
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  // Holding where it is (not following the step from before the fault) until a fresh step.
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);
  // A trigger is dropped while the inference thread holds its lock: retry, as the controller
  // does on every update.
  for (int i = 0; i < 100 && std::abs(command("j1/effort")) < 1e-9; ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    EXPECT_EQ(update(), controller_interface::return_type::OK);
  }
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));
  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(ControllerSafetyTest, RefusesAReactionAnExecutorCannotApply)
{
  init_checked("damp");  // no fault_damping: PdEffortExecutor cannot damp
  EXPECT_EQ(controller.configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(ControllerSafetyTest, ErrorWritesTheSafeValuesAndReturnsAnError)
{
  init_checked("error");
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::ERROR);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);
}

TEST_F(ControllerSafetyTest, DampDampsOnEveryUpdateUntilReactivated)
{
  init_checked("damp", {{"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}});
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);  // the controller stays active
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);
  set_state("j1/velocity", 1.0);  // the check passes again: still damping, not the policy
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 1.0);

  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/velocity", 0.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));  // following the policy again
}

TEST_F(ControllerSafetyTest, HoldKeepsThePoseOfTheFault)
{
  init_checked("hold");
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 0.0);  // at the pose of the fault
  set_state("j1/position", 1.5);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (1.0 - 1.5));
}

TEST_F(ControllerSafetyTest, NeutralCommandsKeepFollowingThePolicy)
{
  init_checked("neutral_commands");
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));
}

TEST_F(ControllerSafetyTest, LogKeepsFollowingThePolicy)
{
  init_checked("log");
  start();
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), 10.0 * (4.5 - 1.0));
}

TEST_F(ControllerSafetyTest, AFaultDuringATransitionTakesOverAtOnceAndReactivationRampsAgain)
{
  init_checked(
    "damp", {{"pd.fault_damping.j1", 2.0},
             {"pd.fault_damping.j2", 2.0},
             {"walk.transition_time", 0.1},
             {"policy_rate", 25.0}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  // 20 ms updates over a 0.1 s ramp from q1 = 1 to the reference 4.5.
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_NEAR(command("j1/effort"), 10.0 * 0.2 * (4.5 - 1.0), 1e-9);

  set_state("j1/velocity", 20.0);  // mid-ramp: damping now, the ramp does not finish first
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);

  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  set_state("j1/velocity", 0.0);  // check_on_activation refuses a failing check
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // a new ramp from the joints
  EXPECT_NEAR(command("j1/effort"), 10.0 * 0.2 * (4.5 - 1.0), 1e-9);
}

TEST_F(ControllerSafetyTest, NeutralCommandsKeepTheTransitionGoing)
{
  init_checked("neutral_commands", {{"walk.transition_time", 0.1}, {"policy_rate", 25.0}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  set_state("j1/velocity", 20.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_NEAR(command("j1/effort"), 10.0 * 0.4 * (4.5 - 1.0), 1e-9);
}

TEST_F(ControllerSafetyTest, AFailedStepUsesOnPolicyFailure)
{
  init_checked(
    "error",
    {{"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}, {"on_policy_failure", "damp"}});
  start();
  set_state("j1/position", std::nan(""));  // the model answers NaN: the step fails
  set_state("j1/velocity", 1.0);
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 1.0);
}

TEST_F(ControllerSafetyTest, ReactsAtOnceWithAsyncInference)
{
  init_checked(
    "damp",
    {{"pd.fault_damping.j1", 2.0}, {"pd.fault_damping.j2", 2.0}, {"async_inference", true}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);  // triggers a step, holds
  set_state("j1/velocity", 20.0);
  // Whether or not the step finished: damping now, not after the inference.
  EXPECT_EQ(update(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(update(), controller_interface::return_type::OK);  // the step's result is ignored
  EXPECT_DOUBLE_EQ(command("j1/effort"), -2.0 * 20.0);
  ASSERT_EQ(controller.get_node()->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PolicyControllerTest, PublishesTheAgeOfEachInputOfTheStep)
{
  init(
    {{"policies", StringArray{"walk", "jump"}},
     {"jump.preprocessor", "policy_framework/ConcatPreprocessor"},
     {"jump.input_entries", StringArray{"j3/position", "j2/position", "j1/position"}},
     {"jump.model_path", std::string(TEST_MODELS_DIR) + "/affine.onnx"},
     {"jump.postprocessor", "policy_framework/SplitPostprocessor"},
     {"jump.output_entries", StringArray{"j1/position", "j2/position"}}});
  ASSERT_EQ(controller.configure().id(), State::PRIMARY_STATE_INACTIVE);
  assign();
  ASSERT_EQ(controller.get_node()->activate().id(), State::PRIMARY_STATE_ACTIVE);
  EXPECT_TRUE(std::isnan(controller.input_age_ms("walk.nothing")));  // not an input
  set_state("j1/position", 1.0);
  set_state("j2/position", 2.0);
  set_state("j3/position", 3.0);
  ASSERT_EQ(update(), controller_interface::return_type::OK);
  // State interfaces are stamped when read, in this update: about 0 ms old.
  const double age = controller.input_age_ms("walk.j1/position");
  EXPECT_GE(age, 0.0);
  EXPECT_LT(age, 1000.0);
  EXPECT_DOUBLE_EQ(controller.input_age_ms("jump.j1/position"), 0.0);  // inactive: unknown
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
