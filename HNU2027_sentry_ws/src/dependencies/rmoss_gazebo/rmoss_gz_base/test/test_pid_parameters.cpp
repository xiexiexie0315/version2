// Copyright 2026 HNU RoboMaster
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

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rmoss_gz_base/pid.hpp"

namespace
{

rclcpp::Node::SharedPtr createNode(const std::vector<rclcpp::Parameter> & overrides = {})
{
  static unsigned int sequence = 0;
  rclcpp::NodeOptions options;
  options.parameter_overrides(overrides);
  return std::make_shared<rclcpp::Node>(
    "pid_parameter_test_" + std::to_string(sequence++), options);
}

TEST(PidParameters, ExplicitDefaultsKeepUpperAndLowerLimitsDistinct)
{
  auto node = createNode();
  rmoss_gz_base::PidParam defaults{};
  defaults.p = 2.0;
  defaults.i = 0.5;
  defaults.d = 0.1;
  defaults.imin = -0.75;
  defaults.imax = 0.25;
  defaults.cmdmin = -2.0;
  defaults.cmdmax = 3.0;
  defaults.offset = 0.15;
  rmoss_gz_base::declare_pid_parameter(node, "axis_pid", defaults);

  EXPECT_DOUBLE_EQ(node->get_parameter("axis_pid.imin").as_double(), -0.75);
  EXPECT_DOUBLE_EQ(node->get_parameter("axis_pid.imax").as_double(), 0.25);
}

TEST(PidParameters, RosOverridesPopulateEveryFieldWithoutOverwritingTheLowerLimit)
{
  auto node = createNode(
    {rclcpp::Parameter("axis_pid.p", 2.0),
      rclcpp::Parameter("axis_pid.i", 0.5),
      rclcpp::Parameter("axis_pid.d", 0.1),
      rclcpp::Parameter("axis_pid.imin", -0.6),
      rclcpp::Parameter("axis_pid.imax", 0.2),
      rclcpp::Parameter("axis_pid.cmdmin", -2.0),
      rclcpp::Parameter("axis_pid.cmdmax", 3.0),
      rclcpp::Parameter("axis_pid.offset", 0.15)});
  rmoss_gz_base::declare_pid_parameter(node, "axis_pid");
  rmoss_gz_base::PidParam loaded{};
  rmoss_gz_base::get_pid_parameter(node, "axis_pid", loaded);

  EXPECT_DOUBLE_EQ(loaded.p, 2.0);
  EXPECT_DOUBLE_EQ(loaded.i, 0.5);
  EXPECT_DOUBLE_EQ(loaded.d, 0.1);
  EXPECT_DOUBLE_EQ(loaded.imin, -0.6);
  EXPECT_DOUBLE_EQ(loaded.imax, 0.2);
  EXPECT_DOUBLE_EQ(loaded.cmdmin, -2.0);
  EXPECT_DOUBLE_EQ(loaded.cmdmax, 3.0);
  EXPECT_DOUBLE_EQ(loaded.offset, 0.15);
}

TEST(PidParameters, LoadedLimitsClampTheActualPidIntegralInBothDirections)
{
  auto node = createNode(
    {rclcpp::Parameter("axis_pid.p", 0.0),
      rclcpp::Parameter("axis_pid.i", 1.0),
      rclcpp::Parameter("axis_pid.d", 0.0),
      rclcpp::Parameter("axis_pid.imin", -0.75),
      rclcpp::Parameter("axis_pid.imax", 0.25)});
  rmoss_gz_base::declare_pid_parameter(node, "axis_pid");
  rmoss_gz_base::PidParam loaded{};
  rmoss_gz_base::get_pid_parameter(node, "axis_pid", loaded);

  ignition::math::PID pid;
  pid.Init(
    loaded.p, loaded.i, loaded.d, loaded.imax, loaded.imin,
    loaded.cmdmax, loaded.cmdmin, loaded.offset);

  double proportional, integral, derivative;
  pid.Update(10.0, std::chrono::seconds(1));
  pid.Errors(proportional, integral, derivative);
  EXPECT_DOUBLE_EQ(integral, 0.25);

  pid.Reset();
  pid.Update(-10.0, std::chrono::seconds(1));
  pid.Errors(proportional, integral, derivative);
  EXPECT_DOUBLE_EQ(integral, -0.75);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
