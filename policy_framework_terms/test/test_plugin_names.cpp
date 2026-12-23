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

#include <string>

#include "pluginlib/class_loader.hpp"
#include "policy_framework/interfaces/observation_term.hpp"

TEST(PluginNames, TheTermsAreFoundByTheirNameAndTheirFormerOne)
{
  pluginlib::ClassLoader<policy_framework::ObservationTerm> loader(
    "policy_framework", "policy_framework::ObservationTerm");
  for (const std::string term :
       {"TwistCommandTerm", "ScalarTerm", "PositionCommandTerm", "QuaternionCommandTerm",
        "PoseCommandTerm"})
  {
    EXPECT_NE(loader.createSharedInstance("policy_framework_terms/" + term), nullptr) << term;
    EXPECT_NE(loader.createSharedInstance("policy_framework_mjlab/" + term), nullptr) << term;
  }
}
