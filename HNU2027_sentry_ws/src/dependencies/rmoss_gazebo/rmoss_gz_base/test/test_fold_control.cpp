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

#include "geometry_msgs/msg/twist.hpp"
#include "gtest/gtest.h"
#include "ignition/msgs/imu.pb.h"
#include "ignition/msgs/model.pb.h"
#include "ignition/transport/Node.hh"
#include "rclcpp/rclcpp.hpp"
#include "rmoss_gz_base/rmua19_robot_base_node.hpp"
#include "rmoss_interfaces/msg/fold_cmd.hpp"
#include "rmoss_interfaces/msg/fold_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{

using FoldCmd = rmoss_interfaces::msg::FoldCmd;
using FoldState = rmoss_interfaces::msg::FoldState;
constexpr double kFoldedPosition = 1.57079633;

class FoldControl : public ::testing::Test
{
protected:
  void createBase(
    bool gimbal = false, double motion_timeout = 2.0, bool fold = true,
    const std::vector<rclcpp::Parameter> & extra = {})
  {
    static unsigned int sequence = 0;
    robot_ = "fold_test_" + std::to_string(sequence++);
    joint_topic_ = "/world/test_world/model/" + robot_ + "/joint_state";
    fold_topic_ = "/model/" + robot_ + "/joint/fold_roll/cmd_vel";
    yaw_topic_ = "/model/" + robot_ + "/joint/small_yaw/cmd_vel";
    big_yaw_topic_ = "/model/" + robot_ + "/joint/big_yaw/cmd_vel";
    imu_topic_ = "/world/test_world/model/" + robot_ + "/link/pitch_link/sensor/gimbal_imu/imu";
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + robot_});
    std::vector<rclcpp::Parameter> parameters{
      {"robot_name", robot_}, {"world_name", "test_world"},
      {"modules.chassis", false}, {"modules.gimbal", gimbal}, {"modules.shooter", false},
      {"modules.fold", fold}, {"gz_topics.gimbal_yaw_cmd", yaw_topic_},
      {"gz_topics.gimbal_imu", imu_topic_},
      {"gimbal_controller.yaw_pid.p", 2.0}, {"gimbal_controller.yaw_pid.i", 0.0},
      {"gimbal_controller.yaw_pid.d", 0.0}, {"gimbal_controller.pitch_pid.p", 2.0},
      {"gimbal_controller.pitch_pid.i", 0.0}, {"gimbal_controller.pitch_pid.d", 0.0},
      {"gimbal_controller.fold.feedback_timeout", 0.15},
      {"gimbal_controller.fold.motion_timeout", motion_timeout}};
    parameters.insert(parameters.end(), extra.begin(), extra.end());
    options.parameter_overrides(parameters);
    base_ = std::make_shared<rmoss_gz_base::Rmua19RobotBaseNode>(options);
    driver_ = std::make_shared<rclcpp::Node>(robot_ + "_driver");
    command_pub_ = driver_->create_publisher<FoldCmd>("/" + robot_ + "/robot_base/fold_cmd", 10);
    gimbal_pub_ = driver_->create_publisher<sensor_msgs::msg::JointState>(
      "/" + robot_ + "/cmd_gimbal_joint", 10);
    state_sub_ = driver_->create_subscription<FoldState>(
      "/" + robot_ + "/robot_base/fold_state", rclcpp::QoS(1).transient_local(),
      [this](const FoldState & state) {state_ = state; ++states_;});
    executor_.add_node(base_->get_node_base_interface());
    executor_.add_node(driver_);
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        fold_topic_, [this](const ignition::msgs::Double & value) {
          std::lock_guard<std::mutex> lock(mutex_);
          velocity_ = value.data();
          ++velocities_;
        }));
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        yaw_topic_, [this](const ignition::msgs::Double & value) {
          std::lock_guard<std::mutex> lock(mutex_);
          yaw_velocity_ = value.data();
          ++yaw_velocities_;
        }));
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        big_yaw_topic_, [this](const ignition::msgs::Double & value) {
          std::lock_guard<std::mutex> lock(mutex_);
          big_yaw_velocity_ = value.data();
          ++big_yaw_velocities_;
        }));
    joint_pub_ = transport_.Advertise<ignition::msgs::Model>(joint_topic_);
    if (gimbal) {
      imu_pub_ = transport_.Advertise<ignition::msgs::IMU>(imu_topic_);
      imu_.mutable_orientation()->set_w(1.0);
    }
    if (fold) {
      ASSERT_TRUE(
        wait(
          [this]() {
            return command_pub_->get_subscription_count() == 1 && joint_pub_.HasConnections();
          }));
    }
  }

  bool wait(const std::function<bool()> & condition, double timeout = 4.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    while (std::chrono::steady_clock::now() < end) {
      if (publish_feedback_) {
        joint_pub_.Publish(joints_);
      }
      if (imu_pub_) {
        imu_pub_.Publish(imu_);
      }
      executor_.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  void settle(double seconds = 0.2)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    ASSERT_TRUE(wait([&end]() {return std::chrono::steady_clock::now() >= end;}));
  }

  void feedback(double position, double velocity = 0.0, const std::string & name = "fold_roll")
  {
    joints_.Clear();
    auto * joint = joints_.add_joint();
    joint->set_name(name);
    joint->mutable_axis1()->set_position(position);
    joint->mutable_axis1()->set_velocity(velocity);
    publish_feedback_ = true;
    const auto before = states_;
    ASSERT_TRUE(
      wait(
        [this, position, velocity, before]() {
          return states_ > before && std::abs(state_.position - position) < 1e-6 &&
          std::abs(state_.velocity - velocity) < 1e-6;
        }));
  }

  void command(uint8_t command, uint8_t tid = 0)
  {
    FoldCmd msg;
    msg.command = command;
    msg.tid = tid;
    command_pub_->publish(msg);
  }

  void expectState(uint8_t state, uint8_t error = FoldState::ERROR_NONE)
  {
    ASSERT_TRUE(
      wait(
        [this, state, error]() {
          return states_ > 0 && state_.state == state && state_.error_code == error;
        })) << "Unexpected fold state: " << static_cast<int>(state_.state) <<
      " error: " << static_cast<int>(state_.error_code);
  }

  void expectVelocity(double velocity)
  {
    ASSERT_TRUE(
      wait(
        [this, velocity]() {
          std::lock_guard<std::mutex> lock(mutex_);
          return velocities_ > 0 && std::abs(velocity_ - velocity) < 1e-5;
        }));
  }

  void gimbalCommand()
  {
    sensor_msgs::msg::JointState msg;
    msg.name = {"gimbal_yaw_joint", "gimbal_pitch_joint"};
    msg.position = {0.2, 0.0};
    gimbal_pub_->publish(msg);
  }

  void expectYaw(double velocity)
  {
    ASSERT_TRUE(
      wait(
        [this, velocity]() {
          std::lock_guard<std::mutex> lock(mutex_);
          return yaw_velocities_ > 0 && std::abs(yaw_velocity_ - velocity) < 1e-5;
        }));
  }

  void TearDown() override
  {
    publish_feedback_ = false;
    joint_pub_ = ignition::transport::Node::Publisher();
    imu_pub_ = ignition::transport::Node::Publisher();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    transport_.Unsubscribe(fold_topic_);
    transport_.Unsubscribe(yaw_topic_);
    transport_.Unsubscribe(big_yaw_topic_);
    if (base_) {
      executor_.remove_node(base_->get_node_base_interface());
      executor_.remove_node(driver_);
    }
    base_.reset();
    driver_.reset();
  }

  std::string robot_, joint_topic_, fold_topic_, yaw_topic_, big_yaw_topic_, imu_topic_;
  std::shared_ptr<rmoss_gz_base::Rmua19RobotBaseNode> base_;
  rclcpp::Node::SharedPtr driver_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<FoldCmd>::SharedPtr command_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gimbal_pub_;
  rclcpp::Subscription<FoldState>::SharedPtr state_sub_;
  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher joint_pub_, imu_pub_;
  ignition::msgs::Model joints_;
  ignition::msgs::IMU imu_;
  FoldState state_;
  std::mutex mutex_;
  unsigned int states_{0}, velocities_{0}, yaw_velocities_{0}, big_yaw_velocities_{0};
  double velocity_{0}, yaw_velocity_{0}, big_yaw_velocity_{0};
  bool publish_feedback_{false};
};

TEST_F(FoldControl, NoFeedbackNeverClaimsCompletionOrDrivesTheJoint)
{
  createBase();
  expectState(FoldState::UNKNOWN);
  EXPECT_TRUE(std::isnan(state_.position));
  command(FoldCmd::FOLD);
  expectState(FoldState::FAULT, FoldState::FEEDBACK_TIMEOUT);
  expectVelocity(0.0);
}

TEST_F(FoldControl, BootingFoldedHoldsTheMeasuredPosture)
{
  createBase();
  feedback(kFoldedPosition);
  expectState(FoldState::FOLDED);
  expectVelocity(0.0);
}

TEST_F(FoldControl, FoldAndUnfoldUseActualPositionAndVelocity)
{
  createBase();
  feedback(0.0);
  expectState(FoldState::UNFOLDED);
  command(FoldCmd::FOLD);
  expectState(FoldState::FOLDING);
  expectVelocity(1.0);
  feedback(kFoldedPosition, 0.2);
  expectState(FoldState::FOLDING);
  feedback(kFoldedPosition);
  expectState(FoldState::FOLDED);
  command(FoldCmd::UNFOLD);
  expectState(FoldState::UNFOLDING);
  expectVelocity(-1.0);
  feedback(0.0);
  expectState(FoldState::UNFOLDED);
  expectVelocity(0.0);
}

TEST_F(FoldControl, MissingJointDoesNotBecomeAZeroAngleMeasurement)
{
  createBase();
  joints_.add_joint()->set_name("fold_roll_extra");
  publish_feedback_ = true;
  settle();
  expectState(FoldState::UNKNOWN);
  EXPECT_TRUE(std::isnan(state_.position));
  feedback(0.2, 0.0, robot_ + "::fold_roll");
  expectState(FoldState::UNKNOWN);
}

TEST_F(FoldControl, MissingAxisFeedbackCannotRefreshTheWatchdog)
{
  createBase();
  feedback(0.0);
  command(FoldCmd::FOLD);
  expectVelocity(1.0);
  joints_.mutable_joint(0)->clear_axis1();
  expectState(FoldState::FAULT, FoldState::FEEDBACK_TIMEOUT);
  expectVelocity(0.0);
}

TEST_F(FoldControl, NonfiniteFeedbackCannotRefreshTheWatchdog)
{
  createBase();
  feedback(0.0);
  command(FoldCmd::FOLD);
  expectVelocity(1.0);
  joints_.mutable_joint(0)->mutable_axis1()->set_position(
    std::numeric_limits<double>::quiet_NaN());
  expectState(FoldState::FAULT, FoldState::FEEDBACK_TIMEOUT);
  expectVelocity(0.0);
}

TEST_F(FoldControl, RepeatedRequestCannotResetTimeoutOrSilentlyRetryAFault)
{
  createBase(false, 0.25);
  feedback(0.0);
  command(FoldCmd::FOLD, 7);
  expectState(FoldState::FOLDING);
  ASSERT_TRUE(
    wait(
      [this]() {
        command(FoldCmd::FOLD, 7);
        return state_.state == FoldState::FAULT;
      }));
  expectState(FoldState::FAULT, FoldState::MOTION_TIMEOUT);
  command(FoldCmd::FOLD, 7);
  settle(0.1);
  expectState(FoldState::FAULT, FoldState::MOTION_TIMEOUT);
  expectVelocity(0.0);
  command(FoldCmd::FOLD, 8);
  expectState(FoldState::FOLDING);
  EXPECT_EQ(state_.tid, 8u);
}

TEST_F(FoldControl, PowerOffStopsAndRequiresAnExplicitNewRequest)
{
  createBase();
  feedback(0.0);
  command(FoldCmd::FOLD, 1);
  expectVelocity(1.0);
  auto power = std::make_shared<std_msgs::msg::Bool>();
  power->data = false;
  base_->enable_power_cb(power);
  expectVelocity(0.0);
  expectState(FoldState::FAULT, FoldState::POWER_DISABLED);
  power->data = true;
  base_->enable_power_cb(power);
  settle(0.1);
  expectState(FoldState::FAULT, FoldState::POWER_DISABLED);
  command(FoldCmd::FOLD, 2);
  expectState(FoldState::FOLDING);
  expectVelocity(1.0);
}

TEST_F(FoldControl, GimbalIsPausedUntilUnfoldedAndDoesNotReplayOldTargets)
{
  createBase(true);
  feedback(0.0);
  expectState(FoldState::UNFOLDED);
  gimbalCommand();
  expectYaw(0.4);
  command(FoldCmd::FOLD);
  expectState(FoldState::FOLDING);
  expectYaw(0.0);
  feedback(kFoldedPosition);
  expectState(FoldState::FOLDED);
  gimbalCommand();
  settle(0.1);
  expectYaw(0.0);
  command(FoldCmd::UNFOLD);
  feedback(0.0);
  expectState(FoldState::UNFOLDED);
  settle(0.1);
  expectYaw(0.0);
  gimbalCommand();
  expectYaw(0.4);
}

TEST_F(FoldControl, FoldOnlyKeepsAimingInterfacesDisabled)
{
  createBase();
  feedback(0.0);
  expectState(FoldState::UNFOLDED);
  EXPECT_EQ(driver_->count_subscribers("/" + robot_ + "/robot_base/gimbal_cmd"), 0u);
  EXPECT_EQ(driver_->count_subscribers("/" + robot_ + "/cmd_gimbal_joint"), 0u);
  EXPECT_EQ(driver_->count_publishers("/" + robot_ + "/robot_base/gimbal_state"), 0u);
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(yaw_velocities_, 0u);
}

TEST_F(FoldControl, GimbalFoldParametersControlPidAndVelocityLimit)
{
  createBase(
    false, 2.0, true,
    {rclcpp::Parameter("gimbal_controller.fold.max_velocity", 0.4),
      rclcpp::Parameter("gimbal_controller.fold.pid.p", 2.0)});
  feedback(kFoldedPosition - 0.1);
  command(FoldCmd::FOLD);
  expectState(FoldState::FOLDING);
  expectVelocity(0.2);
  feedback(0.0);
  expectVelocity(0.4);
}

TEST_F(FoldControl, FoldingDoesNotInterruptBigYawCompensation)
{
  createBase(
    true, 2.0, true,
    {rclcpp::Parameter("modules.chassis", true),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true)});
  feedback(0.0);
  expectState(FoldState::UNFOLDED);
  gimbalCommand();
  expectYaw(0.4);
  auto chassis = driver_->create_publisher<geometry_msgs::msg::Twist>(
    "/" + robot_ + "/cmd_vel", 10);
  geometry_msgs::msg::Twist spin;
  spin.angular.z = 0.6;
  ASSERT_TRUE(
    wait(
      [this, &chassis, &spin]() {
        chassis->publish(spin);
        std::lock_guard<std::mutex> lock(mutex_);
        return big_yaw_velocities_ > 0 && std::abs(big_yaw_velocity_ + 0.6) < 1e-5;
      }));
  command(FoldCmd::FOLD);
  expectState(FoldState::FOLDING);
  expectYaw(0.0);
  feedback(kFoldedPosition);
  expectState(FoldState::FOLDED);
  ASSERT_TRUE(
    wait(
      [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        return big_yaw_velocities_ > 0 && std::abs(big_yaw_velocity_ + 0.6) < 1e-5;
      }));
}

TEST_F(FoldControl, CompletedFoldCommandDoesNotRestartMotionForVelocityNoise)
{
  createBase(false, 0.25);
  feedback(0.0);
  command(FoldCmd::UNFOLD, 1);
  // Startup can already report UNFOLDED; wait for this command's completion.
  ASSERT_TRUE(
    wait([this]() {return state_.tid == 1 && state_.state == FoldState::UNFOLDED;}));
  feedback(0.0, 0.06);
  settle(0.5);
  expectState(FoldState::UNFOLDED);
  expectVelocity(0.0);
}

TEST_F(FoldControl, DisabledFoldModuleDoesNotExposeFoldControl)
{
  createBase(false, 2.0, false);
  settle();
  EXPECT_EQ(command_pub_->get_subscription_count(), 0u);
  EXPECT_EQ(driver_->count_publishers("/" + robot_ + "/robot_base/fold_state"), 0u);
  EXPECT_EQ(velocities_, 0u);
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
