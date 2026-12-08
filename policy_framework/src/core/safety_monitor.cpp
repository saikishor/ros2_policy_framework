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

#include "policy_framework/core/safety_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <fmt/format.h>

#include "pinocchio/multibody/model.hpp"
#include "pinocchio/parsers/urdf.hpp"

namespace policy_framework
{

std::string SafetyMonitor::describe(const Violation & violation) const
{
  switch (violation.check) {
    case Check::TILT:
      if (std::isnan(violation.value)) {return "non-finite IMU orientation (safety.max_tilt)";}
      return fmt::format("tilt of {} rad above safety.max_tilt", violation.value);
    case Check::JOINT_POSITION: {
        const auto & joints = violation.joints;
        std::string joints_text;
        for (size_t i = 0; i < joints.size(); ++i) {
          joints_text += fmt::format(
            "{}{} at {}", i > 0 ? ", " : "", joint_name(joints[i]), violation.positions[i]);
        }
        return fmt::format(
          "joint{} {} outside {} limits minus safety.position_margin",
          joints.size() > 1 ? "s" : "", joints_text, joints.size() > 1 ? "their" : "its");
      }
    case Check::INPUT_AGE:
      return fmt::format("observation {} s old, above safety.max_input_age", violation.value);
  }
  return "unknown check";
}

void SafetyMonitor::configure(const Config & config, const DataStore & commands, DataStore & state)
{
  config_ = config;
  orientation_.clear();
  positions_.clear();
  if (config.max_tilt > 0.0) {
    if (config.imu.empty()) {
      throw std::invalid_argument("safety.max_tilt needs safety.imu");
    }
    for (const auto * axis : {"x", "y", "z", "w"}) {
      orientation_.push_back(state.add(config.imu + "/orientation." + axis));
    }
  }
  const std::string suffix = "/position";
  for (const auto & name : commands.names()) {
    if (name.size() <= suffix.size() ||
      name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0)
    {
      continue;
    }
    const auto joint = name.substr(0, name.size() - suffix.size());
    if (const auto it = config.joint_limits.find(joint); it != config.joint_limits.end()) {
      positions_.push_back(
        {joint, state.add(joint + "/position"), it->second.first + config.position_margin,
          it->second.second - config.position_margin});
    }
  }
  for (const auto check : {Check::TILT, Check::JOINT_POSITION, Check::INPUT_AGE}) {
    violations_[bit(check)] = {false, check, 0.0, {}, {}};
  }
  auto & joint = violations_[bit(Check::JOINT_POSITION)];
  joint.joints.reserve(positions_.size());
  joint.positions.reserve(positions_.size());
}

const SafetyMonitor::Violations & SafetyMonitor::check(
  const DataStore & state, double observation_stamp, double now, const Checks & skipped) const
{
  auto & v = violations_;
  for (auto & c : v) {c.violated = false;}
  auto & tilt_v = v[bit(Check::TILT)];
  auto & joint = v[bit(Check::JOINT_POSITION)];
  auto & age = v[bit(Check::INPUT_AGE)];
  joint.joints.clear();  // keeps the capacity reserved at configure()
  joint.positions.clear();
  if (!skipped[bit(Check::TILT)] && !orientation_.empty() && state.all_received(orientation_)) {
    const double x = state.get(orientation_[0]);
    const double y = state.get(orientation_[1]);
    const double z = state.get(orientation_[2]);
    const double w = state.get(orientation_[3]);
    const double norm2 = x * x + y * y + z * z + w * w;
    // A non-finite orientation is a failing IMU: no tilt can be ruled out, so it is a violation
    // (NaN would otherwise pass every comparison below).
    if (!std::isfinite(norm2)) {
      tilt_v.violated = true;
      tilt_v.value = std::numeric_limits<double>::quiet_NaN();
    } else if (norm2 > 0.0) {
      // z component of the IMU z axis in the world: the cosine of the tilt.
      const double c = std::clamp(1.0 - 2.0 * (x * x + y * y) / norm2, -1.0, 1.0);
      const double tilt = std::acos(c);
      if (tilt > config_.max_tilt) {
        tilt_v.violated = true;
        tilt_v.value = tilt;
      }
    }
  }
  for (size_t i = 0; i < positions_.size(); ++i) {
    if (skipped[bit(Check::JOINT_POSITION)]) {break;}
    const auto & j = positions_[i];
    if (!state.received(j.index)) {continue;}
    const double q = state.get(j.index);
    // Negated so a NaN position (a failing encoder) is outside the limits too.
    if (!(q >= j.lower && q <= j.upper)) {
      joint.violated = true;
      joint.joints.push_back(i);
      joint.positions.push_back(q);
    }
  }
  if (!skipped[bit(Check::INPUT_AGE)] && config_.max_input_age > 0.0 &&
    observation_stamp > 0.0 && now - observation_stamp > config_.max_input_age)
  {
    age.violated = true;
    age.value = now - observation_stamp;
  }
  return v;
}

std::map<std::string, std::pair<double, double>> SafetyMonitor::joint_limits_from_urdf(
  const std::string & urdf)
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML(urdf, model);
  std::map<std::string, std::pair<double, double>> limits;
  for (pinocchio::JointIndex j = 1; j < model.joints.size(); ++j) {
    const auto & joint = model.joints[j];
    if (joint.nq() != 1) {continue;}  // continuous (cos, sin) or multi-dof joints
    const double lower = model.lowerPositionLimit[joint.idx_q()];
    const double upper = model.upperPositionLimit[joint.idx_q()];
    if (std::isfinite(lower) && std::isfinite(upper) && lower < upper) {
      limits[model.names[j]] = {lower, upper};
    }
  }
  return limits;
}

}  // namespace policy_framework
