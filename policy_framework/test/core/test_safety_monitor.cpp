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
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <new>
#include <optional>
#include <sstream>
#include <string>

#include "policy_framework/core/safety_monitor.hpp"

// Every allocation of this test binary is counted, to check the real-time path does not allocate.
namespace
{
std::atomic<size_t> g_allocations{0};
}  // namespace

void * operator new(std::size_t size)
{
  ++g_allocations;
  if (void * p = std::malloc(size == 0 ? 1 : size))
  {
    return p;
  }
  throw std::bad_alloc();
}
void operator delete(void * p) noexcept { std::free(p); }
void operator delete(void * p, std::size_t) noexcept { std::free(p); }

using policy_framework::DataStore;
using policy_framework::SafetyMonitor;

namespace
{

class SafetyMonitorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    commands.add("j1/position");
    commands.add("j2/position");
    commands.add("j1/stiffness");
  }

  void configure() { monitor.configure(config, commands, state); }

  void set(const std::string & name, double v) { state.set(state.index(name), v, 0.0); }

  /// IMU orientation turned by @p angle about the x axis.
  void tilt_imu(double angle)
  {
    set("imu/orientation.x", std::sin(angle / 2));
    set("imu/orientation.y", 0.0);
    set("imu/orientation.z", 0.0);
    set("imu/orientation.w", std::cos(angle / 2));
  }

  SafetyMonitor::Config config;
  SafetyMonitor monitor;
  /// @return The violation of @p check, see SafetyMonitor::check().
  std::optional<SafetyMonitor::Violation> violated(
    SafetyMonitor::Check check, double observation_stamp, double now)
  {
    const auto & v = monitor.check(state, observation_stamp, now)[SafetyMonitor::bit(check)];
    return v.violated ? std::optional{v} : std::nullopt;
  }
  /// @return true when no check is violated.
  bool passes(double observation_stamp, double now)
  {
    const auto v = monitor.check(state, observation_stamp, now);
    return std::none_of(v.begin(), v.end(), [](const auto & c) { return c.violated; });
  }

  DataStore commands;
  DataStore state;
};

}  // namespace

TEST_F(SafetyMonitorTest, EveryCheckIsOffByDefault)
{
  configure();
  EXPECT_EQ(state.size(), 0u);  // reads nothing
  EXPECT_TRUE(passes(1.0, 1000.0));
}

TEST_F(SafetyMonitorTest, DetectsATiltAboveTheLimit)
{
  config.max_tilt = 0.5;
  config.imu = "imu";
  configure();
  EXPECT_TRUE(state.find("imu/orientation.w").has_value());
  EXPECT_TRUE(passes(0.0, 0.0));  // no orientation yet: nothing to check

  tilt_imu(0.4);
  EXPECT_TRUE(passes(0.0, 0.0));
  tilt_imu(-0.6);
  const auto v = violated(SafetyMonitor::Check::TILT, 0.0, 0.0);
  ASSERT_TRUE(v);
  EXPECT_EQ(v->check, SafetyMonitor::Check::TILT);
  EXPECT_NEAR(v->value, 0.6, 1e-9);
  EXPECT_NE(monitor.describe(*v).find("tilt"), std::string::npos);
}

TEST_F(SafetyMonitorTest, ANonFiniteOrientationIsATilt)
{
  config.max_tilt = 0.5;
  config.imu = "imu";
  configure();
  tilt_imu(0.0);
  set("imu/orientation.x", std::nan(""));
  EXPECT_TRUE(violated(SafetyMonitor::Check::TILT, 0.0, 0.0));
  tilt_imu(0.0);
  set("imu/orientation.w", INFINITY);
  EXPECT_TRUE(violated(SafetyMonitor::Check::TILT, 0.0, 0.0));
}

TEST_F(SafetyMonitorTest, TiltNeedsAnImu)
{
  config.max_tilt = 0.5;
  EXPECT_THROW(configure(), std::invalid_argument);
}

TEST_F(SafetyMonitorTest, DetectsAJointPositionOutsideItsLimitsMinusTheMargin)
{
  config.joint_limits = {{"j1", {-1.0, 1.0}}, {"j3", {0.0, 0.1}}};  // j3 is not commanded
  config.position_margin = 0.1;
  configure();
  EXPECT_TRUE(state.find("j1/position").has_value());
  EXPECT_FALSE(state.find("j2/position").has_value());  // no limits
  EXPECT_FALSE(state.find("j3/position").has_value());

  set("j1/position", 0.85);
  EXPECT_TRUE(passes(0.0, 0.0));
  set("j1/position", -0.95);
  const auto v = violated(SafetyMonitor::Check::JOINT_POSITION, 0.0, 0.0);
  ASSERT_TRUE(v);
  EXPECT_EQ(v->check, SafetyMonitor::Check::JOINT_POSITION);
  ASSERT_EQ(v->joints.size(), 1u);
  EXPECT_EQ(monitor.joint_name(v->joints[0]), "j1");
}

TEST_F(SafetyMonitorTest, ANonFiniteJointPositionIsOutsideItsLimits)
{
  config.joint_limits = {{"j1", {-1.0, 1.0}}};
  configure();
  set("j1/position", std::nan(""));
  const auto v = violated(SafetyMonitor::Check::JOINT_POSITION, 0.0, 0.0);
  ASSERT_TRUE(v);
  ASSERT_EQ(v->joints.size(), 1u);
  EXPECT_EQ(monitor.joint_name(v->joints[0]), "j1");
}

TEST_F(SafetyMonitorTest, ListsEveryJointOutsideItsLimits)
{
  config.joint_limits = {{"j1", {-1.0, 1.0}}, {"j2", {-1.0, 1.0}}};
  configure();
  set("j1/position", 1.5);
  set("j2/position", -2.0);
  const auto v = violated(SafetyMonitor::Check::JOINT_POSITION, 0.0, 0.0);
  ASSERT_TRUE(v);
  ASSERT_EQ(v->joints.size(), 2u);
  EXPECT_EQ(monitor.joint_name(v->joints[0]), "j1");
  EXPECT_EQ(monitor.joint_name(v->joints[1]), "j2");
  EXPECT_EQ(v->positions, (std::vector<double>{1.5, -2.0}));
  const auto reason = monitor.describe(*v);
  EXPECT_NE(reason.find("j1"), std::string::npos);
  EXPECT_NE(reason.find("j2"), std::string::npos);
}

TEST_F(SafetyMonitorTest, DoesNotAllocateWhileAJointStaysOrComesBackOutsideItsLimits)
{
  // Checked on every real-time cycle, also while the fault is latched.
  config.joint_limits = {{"j1", {-1.0, 1.0}}, {"j2", {-1.0, 1.0}}};
  configure();
  set("j1/position", 1.5);
  set("j2/position", -2.0);
  const size_t before = g_allocations;
  monitor.check(state, 0.0, 0.0);  // fail
  monitor.check(state, 0.0, 0.0);  // fail
  set("j1/position", 0.0);
  set("j2/position", 0.0);
  monitor.check(state, 0.0, 0.0);  // pass
  set("j2/position", 2.0);
  monitor.check(state, 0.0, 0.0);  // fail
  EXPECT_EQ(g_allocations - before, 0u);
}

TEST_F(SafetyMonitorTest, DetectsAnObservationOlderThanTheLimit)
{
  config.max_input_age = 0.2;
  configure();
  EXPECT_TRUE(passes(0.0, 10.0));  // no step yet: unknown age
  EXPECT_TRUE(passes(9.9, 10.0));
  const auto v = violated(SafetyMonitor::Check::INPUT_AGE, 9.7, 10.0);
  ASSERT_TRUE(v);
  EXPECT_EQ(v->check, SafetyMonitor::Check::INPUT_AGE);
  EXPECT_NEAR(v->value, 0.3, 1e-9);
}

TEST_F(SafetyMonitorTest, ReportsEveryViolatedCheckAtOnce)
{
  config.max_tilt = 0.5;
  config.imu = "imu";
  config.max_input_age = 0.2;
  configure();
  tilt_imu(0.6);
  const auto v = monitor.check(state, 9.7, 10.0);
  EXPECT_TRUE(v[SafetyMonitor::bit(SafetyMonitor::Check::TILT)].violated);
  EXPECT_FALSE(v[SafetyMonitor::bit(SafetyMonitor::Check::JOINT_POSITION)].violated);
  EXPECT_TRUE(v[SafetyMonitor::bit(SafetyMonitor::Check::INPUT_AGE)].violated);
  // A skipped check is not evaluated.
  SafetyMonitor::Checks skipped;
  skipped.set(SafetyMonitor::bit(SafetyMonitor::Check::TILT));
  EXPECT_FALSE(monitor.check(state, 9.7, 10.0, skipped)[0].violated);
}

TEST(SafetyMonitor, ReadsTheJointLimitsOfARobotDescription)
{
  std::ifstream f(TEST_URDF);
  std::stringstream urdf;
  urdf << f.rdbuf();
  const auto limits = SafetyMonitor::joint_limits_from_urdf(urdf.str());
  ASSERT_EQ(limits.count("j1"), 1u);
  EXPECT_DOUBLE_EQ(limits.at("j1").first, -3.2);
  EXPECT_DOUBLE_EQ(limits.at("j2").second, 3.2);
  EXPECT_EQ(limits.count("j3"), 0u);  // continuous: no limits
  EXPECT_THROW(SafetyMonitor::joint_limits_from_urdf("<robot"), std::exception);
}
