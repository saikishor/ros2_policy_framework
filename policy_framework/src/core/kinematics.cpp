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

#include "policy_framework/core/kinematics.hpp"

#include <fmt/format.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/model.hpp"
#include "pinocchio/parsers/urdf.hpp"
#include "urdf_parser/urdf_parser.h"

namespace policy_framework
{

struct Kinematics::Model
{
  pinocchio::Model model;
  pinocchio::Data data;
  std::vector<std::string> joint_names;
  /// Per exposed joint: start in Pinocchio's q and v, and whether q holds (cos, sin).
  std::vector<Eigen::Index> idx_q;
  std::vector<Eigen::Index> idx_v;
  std::vector<bool> unbounded;
  /// A mimic joint of the model, set from an exposed joint by update().
  struct Follower
  {
    Eigen::Index idx_q, idx_v;
    bool unbounded;
    Eigen::Index source;  ///< Index in joint_names() of the joint it mimics
    double multiplier, offset;
  };
  std::vector<Follower> followers;
  Eigen::VectorXd q;  ///< Pinocchio configuration (nq)
  Eigen::VectorXd v;  ///< Pinocchio velocity (nv)
  bool ready = false;
  double stamp = 0.0;
};

namespace
{

using Lock = std::lock_guard<realtime_tools::prio_inherit_recursive_mutex>;

Eigen::Isometry3d to_isometry(const pinocchio::SE3 & t)
{
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = t.rotation();
  out.translation() = t.translation();
  return out;
}

/// Joint angle / displacement @p x written into Pinocchio's configuration @p q at @p idx.
void set_position(Eigen::VectorXd & q, Eigen::Index idx, bool unbounded, double x)
{
  if (unbounded)
  {
    q[idx] = std::cos(x);
    q[idx + 1] = std::sin(x);
  }
  else
  {
    q[idx] = x;
  }
}

struct Mimic
{
  std::string source;
  double multiplier, offset;
};

/// @return The mimic joints of @p urdf by name.
std::map<std::string, Mimic> mimic_joints(const ::urdf::ModelInterface & urdf)
{
  std::map<std::string, Mimic> out;
  for (const auto & [name, joint] : urdf.joints_)
  {
    if (joint->mimic)
    {
      out[name] = {joint->mimic->joint_name, joint->mimic->multiplier, joint->mimic->offset};
    }
  }
  return out;
}

}  // namespace

Kinematics::Kinematics(
  const std::string & robot_description, const std::vector<std::string> & joints,
  const std::vector<std::string> & excluded_joints, bool use_mimic)
: model_(std::make_unique<Model>())
{
  if (!joints.empty() && !excluded_joints.empty())
  {
    throw std::invalid_argument("Kinematics: give either joints or excluded_joints, not both");
  }
  if (robot_description.empty())
  {
    throw std::runtime_error("Kinematics: empty robot description");
  }
  const auto tree = ::urdf::parseURDF(robot_description);
  if (!tree)
  {
    throw std::runtime_error("Kinematics: cannot parse the robot description");
  }
  pinocchio::Model full;
  try
  {
    // Mimic joints are parsed as ordinary joints and set from their joint by update(), rather
    // than with Pinocchio's own mimic joints (buildModelFromXML(..., mimic = true)): Pinocchio
    // 4.0 refuses a mimic joint added before the joint it mimics ("The parent joint of the mimic
    // joint is not in the kinematic tree"), and siblings appear to be added in name order, e.g.
    // a left_finger mimicking a right_finger. See docs/kinematics.rst before switching back.
    pinocchio::urdf::buildModel(tree, full);
  }
  catch (const std::exception & e)
  {
    throw std::runtime_error(
      std::string("Kinematics: cannot parse the robot description: ") + e.what());
  }
  const auto mimics = use_mimic ? mimic_joints(*tree) : std::map<std::string, Mimic>{};
  for (const auto & [name, mimic] : mimics)
  {
    if (mimics.count(mimic.source) || !full.existJointName(mimic.source))
    {
      throw std::runtime_error(
        fmt::format(
          "Kinematics: joint '{}' mimics '{}', which is unknown or a mimic joint itself", name,
          mimic.source));
    }
  }
  auto & m = *model_;
  // Selected joints lock every joint not listed; excluded joints lock the ones listed.
  const bool selected = !joints.empty();
  const auto & listed = selected ? joints : excluded_joints;
  for (const auto & j : listed)
  {
    if (!full.existJointName(j))
    {
      throw std::runtime_error(fmt::format("Kinematics: unknown joint '{}'", j));
    }
    if (selected && mimics.count(j))
    {
      throw std::runtime_error(
        fmt::format(
          "Kinematics: joint '{0}' mimics '{1}': select '{1}' instead", j, mimics.at(j).source));
    }
  }
  if (listed.empty())
  {
    m.model = full;
  }
  else
  {
    const auto in_list = [&](const std::string & name)
    { return std::find(listed.begin(), listed.end(), name) != listed.end(); };
    // Locked at zero angle / displacement; a mimic joint at its offset, as its joint is at zero
    // or it is excluded itself.
    Eigen::VectorXd reference = pinocchio::neutral(full);
    std::vector<pinocchio::JointIndex> locked;
    for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(full.njoints); ++j)
    {
      const auto mimic = mimics.find(full.names[j]);
      const bool is_mimic = mimic != mimics.end();
      // A mimic joint follows the lock of its joint; excluding it locks it too (selecting it
      // was refused above).
      const bool lock = in_list(is_mimic ? mimic->second.source : full.names[j]) != selected ||
                        (is_mimic && in_list(full.names[j]));
      if (!lock)
      {
        continue;
      }
      locked.push_back(j);
      if (is_mimic && full.nvs[j] == 1)
      {
        set_position(reference, full.idx_qs[j], full.nqs[j] == 2, mimic->second.offset);
      }
    }
    m.model = pinocchio::buildReducedModel(full, locked, reference);
  }
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(m.model.njoints); ++j)
  {
    const int nq = m.model.nqs[j];
    if (m.model.nvs[j] != 1 || (nq != 1 && nq != 2))
    {
      throw std::runtime_error(
        fmt::format(
          "Kinematics: joint '{}' is not revolute, continuous or prismatic: leave it out of "
          "the joints or add it to the excluded_joints",
          m.model.names[j]));
    }
    if (mimics.count(m.model.names[j]))
    {
      continue;
    }  // a follower, added below
    m.joint_names.push_back(m.model.names[j]);
    m.idx_q.push_back(m.model.idx_qs[j]);
    m.idx_v.push_back(m.model.idx_vs[j]);
    m.unbounded.push_back(nq == 2);  // continuous joint: (cos, sin)
  }
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(m.model.njoints); ++j)
  {
    const auto it = mimics.find(m.model.names[j]);
    if (it == mimics.end())
    {
      continue;
    }
    // Kept only when its joint is kept (see the locks above), so the joint is exposed.
    const Eigen::Index source =
      std::find(m.joint_names.begin(), m.joint_names.end(), it->second.source) -
      m.joint_names.begin();
    m.followers.push_back(
      {m.model.idx_qs[j], m.model.idx_vs[j], m.model.nqs[j] == 2, source, it->second.multiplier,
       it->second.offset});
  }
  m.data = pinocchio::Data(m.model);
  m.q = pinocchio::neutral(m.model);
  m.v = Eigen::VectorXd::Zero(m.model.nv);
}

Kinematics::~Kinematics() = default;

const std::vector<std::string> & Kinematics::joint_names() const { return model_->joint_names; }

size_t Kinematics::frame(const std::string & link) const
{
  if (const auto index = find_frame(link))
  {
    return *index;
  }
  throw std::runtime_error(fmt::format("Kinematics: unknown link '{}'", link));
}

std::optional<size_t> Kinematics::find_frame(const std::string & link) const
{
  // Links only (BODY frames), so that a joint of the same name cannot match.
  if (!model_->model.existFrame(link, pinocchio::BODY))
  {
    return std::nullopt;
  }
  return model_->model.getFrameId(link, pinocchio::BODY);
}

bool Kinematics::update(const Eigen::VectorXd & q, const Eigen::VectorXd & v, double stamp)
{
  auto & m = *model_;
  const auto n = static_cast<Eigen::Index>(m.joint_names.size());
  if (q.size() != n || v.size() != n)
  {
    throw std::invalid_argument("Kinematics::update: q and v need one value per joint_names()");
  }
  std::unique_lock<realtime_tools::prio_inherit_recursive_mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock())
  {
    return false;
  }
  for (Eigen::Index i = 0; i < n; ++i)
  {
    const auto j = static_cast<size_t>(i);
    set_position(m.q, m.idx_q[j], m.unbounded[j], q[i]);
    m.v[m.idx_v[j]] = v[i];
  }
  for (const auto & f : m.followers)
  {
    set_position(m.q, f.idx_q, f.unbounded, f.multiplier * q[f.source] + f.offset);
    m.v[f.idx_v] = f.multiplier * v[f.source];
  }
  pinocchio::forwardKinematics(m.model, m.data, m.q, m.v);
  pinocchio::updateFramePlacements(m.model, m.data);
  m.ready = true;
  m.stamp = stamp;
  return true;
}

bool Kinematics::ready() const
{
  Lock lock(mutex_);
  return model_->ready;
}

double Kinematics::stamp() const
{
  Lock lock(mutex_);
  return model_->stamp;
}

Eigen::Isometry3d Kinematics::transform(size_t frame) const
{
  Lock lock(mutex_);
  return to_isometry(model_->data.oMf[frame]);
}

Eigen::Isometry3d Kinematics::transform(size_t frame, size_t reference) const
{
  Lock lock(mutex_);
  return to_isometry(model_->data.oMf[reference].actInv(model_->data.oMf[frame]));
}

Eigen::Matrix<double, 6, 1> Kinematics::velocity(size_t frame, Reference reference) const
{
  Lock lock(mutex_);
  return pinocchio::getFrameVelocity(
           model_->model, model_->data, frame,
           reference == Reference::LOCAL ? pinocchio::LOCAL : pinocchio::LOCAL_WORLD_ALIGNED)
    .toVector();
}

Eigen::Quaterniond Kinematics::world_orientation(
  size_t frame, size_t imu_frame, const Eigen::Quaterniond & imu) const
{
  Lock lock(mutex_);
  const auto & o = model_->data.oMf;
  // R_world_frame = R_world_imu * R_root_imu^T * R_root_frame
  return imu * Eigen::Quaterniond(o[imu_frame].rotation().transpose() * o[frame].rotation());
}

Eigen::Vector3d Kinematics::world_angular_velocity(
  size_t frame, size_t imu_frame, const Eigen::Vector3d & imu_angular_velocity) const
{
  Lock lock(mutex_);
  const auto & m = *model_;
  // Of the frame w.r.t. the root, in the frame's axes. A copy: angular() refers to a temporary.
  auto relative = [&](size_t f) -> Eigen::Vector3d
  { return pinocchio::getFrameVelocity(m.model, m.data, f, pinocchio::LOCAL).angular(); };
  // The root turns as the IMU does minus what the joints add; the frame as the root plus what
  // the joints add to it.
  const Eigen::Vector3d root_in_imu = imu_angular_velocity - relative(imu_frame);
  const Eigen::Matrix3d frame_from_imu =
    m.data.oMf[frame].rotation().transpose() * m.data.oMf[imu_frame].rotation();
  return frame_from_imu * root_in_imu + relative(frame);
}

}  // namespace policy_framework
