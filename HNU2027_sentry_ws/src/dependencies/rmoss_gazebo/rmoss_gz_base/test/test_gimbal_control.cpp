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

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "ignition/math/Quaternion.hh"
#include "ignition/msgs/imu.pb.h"
#include "ignition/transport/Node.hh"
#include "rclcpp/rclcpp.hpp"
#include "rmoss_gz_base/rmua19_robot_base_node.hpp"
#include "rmoss_interfaces/msg/gimbal_cmd.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{

class GimbalControl : public ::testing::Test
{
protected:
  void createBase(bool sentry = true, double limit = 0.0, double timeout = 0.0)
  {
    static unsigned int sequence = 0;
    robot_ = "gimbal_test_" + std::to_string(sequence++);
    const auto root = "/model/" + robot_ + "/joint/";
    yaw_topic_ = root + (sentry ? "small_yaw" : "gimbal_yaw_joint") + "/cmd_vel";
    pitch_topic_ = root + (sentry ? "pitch" : "gimbal_pitch_joint") + "/cmd_vel";
    imu_topic_ = "/world/test_world/model/" + robot_ + "/link/" +
      (sentry ? "pitch_link" : "gimbal_pitch") + "/sensor/gimbal_imu/imu";
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + robot_});
    std::vector<rclcpp::Parameter> parameters{
      {"robot_name", robot_}, {"world_name", "test_world"},
      {"modules.chassis", false}, {"modules.gimbal", true}, {"modules.shooter", false},
      {"gimbal_controller.yaw_pid.p", 2.0}, {"gimbal_controller.yaw_pid.i", 0.0},
      {"gimbal_controller.yaw_pid.d", 0.0}, {"gimbal_controller.pitch_pid.p", 2.0},
      {"gimbal_controller.pitch_pid.i", 0.0}, {"gimbal_controller.pitch_pid.d", 0.0},
      {"gimbal_controller.max_yaw_velocity", limit},
      {"gimbal_controller.max_pitch_velocity", limit},
      {"gimbal_controller.feedback_timeout", timeout}};
    if (sentry) {
      parameters.emplace_back("gz_topics.gimbal_yaw_cmd", yaw_topic_);
      parameters.emplace_back("gz_topics.gimbal_pitch_cmd", pitch_topic_);
      parameters.emplace_back("gz_topics.gimbal_imu", imu_topic_);
    }
    options.parameter_overrides(parameters);
    base_ = std::make_shared<rmoss_gz_base::Rmua19RobotBaseNode>(options);
    driver_ = std::make_shared<rclcpp::Node>(robot_ + "_driver");
    joint_pub_ = driver_->create_publisher<sensor_msgs::msg::JointState>(
      "/" + robot_ + "/cmd_gimbal_joint", 10);
    cmd_pub_ = driver_->create_publisher<rmoss_interfaces::msg::GimbalCmd>(
      "/" + robot_ + "/robot_base/gimbal_cmd", 10);
    state_sub_ = driver_->create_subscription<rmoss_interfaces::msg::Gimbal>(
      "/" + robot_ + "/robot_base/gimbal_state", 10,
      [this](const rmoss_interfaces::msg::Gimbal & value) {state_ = value; ++states_;});
    executor_.add_node(base_->get_node_base_interface());
    executor_.add_node(driver_);
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        yaw_topic_, [this](const ignition::msgs::Double & value) {
          std::lock_guard<std::mutex> lock(mutex_);
          yaw_ = value.data();
          ++yaw_samples_;
        }));
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        pitch_topic_, [this](const ignition::msgs::Double & value) {
          std::lock_guard<std::mutex> lock(mutex_);
          pitch_ = value.data();
          ++pitch_samples_;
        }));
    big_topic_ = root + "big_yaw/cmd_vel";
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        big_topic_, [this](const ignition::msgs::Double &) {++big_samples_;}));
    imu_pub_ = transport_.Advertise<ignition::msgs::IMU>(imu_topic_);
    ASSERT_TRUE(
      wait(
        [this]() {
          return joint_pub_->get_subscription_count() > 0 &&
          cmd_pub_->get_subscription_count() > 0 && imu_pub_.HasConnections();
        }));
  }

  bool wait(const std::function<bool()> & condition, double timeout = 5.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  ignition::msgs::IMU orientation(double yaw, double pitch)
  {
    ignition::msgs::IMU msg;
    const ignition::math::Quaterniond q(0.0, pitch, yaw);
    msg.mutable_orientation()->set_w(q.W());
    msg.mutable_orientation()->set_x(q.X());
    msg.mutable_orientation()->set_y(q.Y());
    msg.mutable_orientation()->set_z(q.Z());
    return msg;
  }

  void feedback(double yaw = 0.0, double pitch = 0.0)
  {
    imu_ = orientation(yaw, pitch);
    ASSERT_TRUE(
      wait(
        [this, yaw, pitch]() {
          imu_pub_.Publish(imu_);
          return states_ > 0 && std::abs(state_.yaw - yaw) < 1e-5 &&
          std::abs(state_.pitch - pitch) < 1e-5;
        }));
  }

  void jointCommand(double yaw, double pitch)
  {
    sensor_msgs::msg::JointState msg;
    // Preserve the original logical names, independently of the physical model.
    msg.name = {"gimbal_yaw_joint", "gimbal_pitch_joint"};
    msg.position = {yaw, pitch};
    joint_pub_->publish(msg);
    executor_.spin_some();
  }

  void expectOutput(double yaw, double pitch, bool refresh = true)
  {
    ASSERT_TRUE(
      wait(
        [this, yaw, pitch, refresh]() {
          if (refresh) {
            imu_pub_.Publish(imu_);
          }
          std::lock_guard<std::mutex> lock(mutex_);
          return yaw_samples_ > 0 && pitch_samples_ > 0 &&
          std::abs(yaw_ - yaw) < 1e-5 && std::abs(pitch_ - pitch) < 1e-5;
        })) << "Unexpected Gazebo joint velocity";
  }

  void TearDown() override
  {
    imu_pub_ = ignition::transport::Node::Publisher();
    transport_.Unsubscribe(yaw_topic_);
    transport_.Unsubscribe(pitch_topic_);
    transport_.Unsubscribe(big_topic_);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (base_) {
      executor_.remove_node(base_->get_node_base_interface());
      executor_.remove_node(driver_);
    }
    base_.reset();
    driver_.reset();
  }

  std::string robot_, yaw_topic_, pitch_topic_, imu_topic_, big_topic_;
  std::shared_ptr<rmoss_gz_base::Rmua19RobotBaseNode> base_;
  rclcpp::Node::SharedPtr driver_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<rmoss_interfaces::msg::GimbalCmd>::SharedPtr cmd_pub_;
  rclcpp::Subscription<rmoss_interfaces::msg::Gimbal>::SharedPtr state_sub_;
  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher imu_pub_;
  ignition::msgs::IMU imu_;
  rmoss_interfaces::msg::Gimbal state_;
  std::mutex mutex_;
  double yaw_{0}, pitch_{0};
  unsigned int yaw_samples_{0}, pitch_samples_{0}, states_{0};
  std::atomic<unsigned int> big_samples_{0};
};

TEST_F(GimbalControl, LegacyTopicsAndTwoAxisPidArePreserved)
{
  createBase(false);
  feedback();
  jointCommand(0.2, -0.1);
  expectOutput(0.4, -0.2);
}

TEST_F(GimbalControl, SentryRoutesOriginalCommandsOnlyToSmallYawAndPitch)
{
  createBase();
  feedback(0.1, -0.05);
  jointCommand(0.3, 0.1);
  expectOutput(0.4, 0.3);
  EXPECT_EQ(big_samples_, 0u);
}

TEST_F(GimbalControl, StartupWaitsForFeedbackAndKeepsAnEarlyAbsoluteTarget)
{
  createBase();
  jointCommand(0.6, 0.1);
  expectOutput(0.0, 0.0, false);
  feedback(0.4, -0.1);
  expectOutput(0.4, 0.4);
}

TEST_F(GimbalControl, StartupHoldsMeasuredAttitudeWithoutCommand)
{
  createBase();
  feedback(2.2, 0.15);
  expectOutput(0.0, 0.0);
}

TEST_F(GimbalControl, OriginalRelativeCommandUsesMeasuredAimingAttitude)
{
  createBase();
  feedback(0.2, -0.1);
  rmoss_interfaces::msg::GimbalCmd cmd;
  cmd.yaw_type = cmd.RELATIVE_ANGLE;
  cmd.pitch_type = cmd.RELATIVE_ANGLE;
  cmd.position.yaw = 0.15;
  cmd.position.pitch = 0.05;
  cmd_pub_->publish(cmd);
  expectOutput(0.3, 0.1);
}

TEST_F(GimbalControl, SentryVelocityLimitAppliesToBothAxes)
{
  createBase(true, 0.3);
  feedback();
  jointCommand(0.8, -0.8);
  expectOutput(0.3, -0.3);
}

TEST_F(GimbalControl, MissingOrInvalidFeedbackStopsVelocity)
{
  createBase(true, 0.0, 0.15);
  feedback();
  jointCommand(0.2, -0.1);
  expectOutput(0.4, -0.2);
  // The default quaternion is zero and must not refresh the feedback timer.
  ignition::msgs::IMU invalid;
  ASSERT_TRUE(
    wait(
      [this, &invalid]() {
        imu_pub_.Publish(invalid);
        std::lock_guard<std::mutex> lock(mutex_);
        return yaw_samples_ > 0 && std::abs(yaw_) < 1e-6 && std::abs(pitch_) < 1e-6;
      }));
}

TEST_F(GimbalControl, BadCommandsCannotReplaceTheLastValidTarget)
{
  createBase();
  feedback();
  jointCommand(0.2, -0.1);
  expectOutput(0.4, -0.2);
  jointCommand(std::numeric_limits<double>::quiet_NaN(), 0.9);
  expectOutput(0.4, -0.2);
  sensor_msgs::msg::JointState bad;
  bad.name = {"gimbal_yaw_joint"};
  joint_pub_->publish(bad);
  expectOutput(0.4, -0.2);
}

TEST_F(GimbalControl, InitialYawNearPiAndWrapCrossingRemainContinuous)
{
  createBase();
  feedback(3.12, 0.0);
  jointCommand(3.15, 0.0);
  expectOutput(0.06, 0.0);
  imu_ = orientation(-3.12, 0.0);
  expectOutput(2 * (3.15 - (2 * M_PI - 3.12)), 0.0);
}

TEST_F(GimbalControl, PowerOffSendsZeroToNativeVelocityExecution)
{
  createBase();
  feedback();
  jointCommand(0.2, -0.1);
  expectOutput(0.4, -0.2);
  auto power = std::make_shared<std_msgs::msg::Bool>();
  power->data = false;
  base_->enable_power_cb(power);
  expectOutput(0.0, 0.0);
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
