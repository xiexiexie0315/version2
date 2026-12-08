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
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rmoss_gz_base/chassis_controller.hpp"
#include "rmoss_gz_base/gimbal_controller.hpp"
#include "rmoss_interfaces/msg/posture_cmd.hpp"
#include "rmoss_interfaces/msg/posture_state.hpp"

namespace
{

using Gimbal = rmoss_interfaces::msg::Gimbal;
using FoldState = rmoss_interfaces::msg::FoldState;
using PostureCmd = rmoss_interfaces::msg::PostureCmd;
using PostureState = rmoss_interfaces::msg::PostureState;
constexpr double kFolded = 1.57079633;

template<class T>
class PostureActuator : public rmoss_gz_base::Actuator<T>
{
public:
  void set(const T & value) override {last = value; ++samples;}
  T last{};
  unsigned int samples{0};
};

class PostureControl : public ::testing::Test
{
protected:
  void createControllers(bool scan_enabled = false, double scan_speed = 0.2)
  {
    static unsigned int sequence = 0;
    const auto name = "posture_control_" + std::to_string(sequence++);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + name});
    options.parameter_overrides(
      {rclcpp::Parameter("chassis_controller.follow_yaw", false),
        rclcpp::Parameter("chassis_controller.lower_controller_spin_control", true),
        rclcpp::Parameter("chassis_controller.spin_speed", 0.7),
        rclcpp::Parameter("chassis_controller.command_timeout", 0.15),
        rclcpp::Parameter("gimbal_controller.posture.enabled", true),
        rclcpp::Parameter("gimbal_controller.big_yaw.scan.enabled", scan_enabled),
        rclcpp::Parameter("gimbal_controller.big_yaw.scan.speed", scan_speed),
        rclcpp::Parameter("gimbal_controller.posture.center_timeout", 0.35),
        rclcpp::Parameter("gimbal_controller.posture.transition_timeout", 1.5),
        rclcpp::Parameter("gimbal_controller.big_yaw.center_pid.p", 2.0),
        rclcpp::Parameter("gimbal_controller.big_yaw.feedback_timeout", 0.15),
        rclcpp::Parameter("gimbal_controller.fold.feedback_timeout", 0.15),
        rclcpp::Parameter("gimbal_controller.fold.motion_timeout", 0.35)});
    node_ = std::make_shared<rclcpp::Node>(name, options);
    chassis_output_ = std::make_shared<PostureActuator<geometry_msgs::msg::Twist>>();
    small_output_ = std::make_shared<PostureActuator<Gimbal>>();
    big_output_ = std::make_shared<PostureActuator<Gimbal>>();
    fold_output_ = std::make_shared<PostureActuator<double>>();
    position_ = std::make_shared<rmoss_gz_base::DataSensor<Gimbal>>();
    velocity_ = std::make_shared<rmoss_gz_base::DataSensor<Gimbal>>();
    small_position_ = std::make_shared<rmoss_gz_base::DataSensor<Gimbal>>();
    fold_position_ = std::make_shared<rmoss_gz_base::DataSensor<FoldState>>();
    gimbal_ = std::make_shared<rmoss_gz_base::GimbalController>(
      node_, small_output_, small_position_, "gimbal_controller",
      big_output_, position_, velocity_, fold_output_, fold_position_);
    chassis_ = std::make_shared<rmoss_gz_base::ChassisController>(
      node_, chassis_output_, position_);
    chassis_->set_yaw_rate_callback(
      [this](double value) {gimbal_->set_chassis_yaw_rate(value);});
    gimbal_->set_spin_callback([this](bool enabled) {chassis_->set_spin_enabled(enabled);});
    command_ = node_->create_publisher<PostureCmd>("robot_base/posture_cmd", 10);
    navigation_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    state_sub_ = node_->create_subscription<PostureState>(
      "robot_base/posture_state", rclcpp::QoS(1).transient_local(),
      [this](const PostureState & state) {state_ = state; ++states_;});
    fold_state_sub_ = node_->create_subscription<FoldState>(
      "robot_base/fold_state", rclcpp::QoS(1).transient_local(),
      [this](const FoldState & state) {fold_state_ = state;});
    executor_.add_node(node_);
    ASSERT_TRUE(wait([this]() {return command_->get_subscription_count() == 1;}));
    EXPECT_EQ(node_->count_subscribers("robot_base/fold_cmd"), 0u);
    ASSERT_TRUE(wait([this]() {return states_ > 0;}));
  }

  void feedback()
  {
    Gimbal position, velocity;
    position.yaw = yaw_;
    velocity.yaw = yaw_velocity_;
    if (refresh_big_) {
      position_->update(position, node_->now());
      velocity_->update(velocity, node_->now());
    }
    FoldState folded;
    folded.position = fold_;
    folded.velocity = fold_velocity_;
    if (refresh_fold_) {
      fold_position_->update(folded, node_->now());
    }
    small_position_->update(Gimbal(), node_->now());
  }

  bool wait(const std::function<bool()> & condition, double timeout = 2.0)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    while (std::chrono::steady_clock::now() < end) {
      feedback();
      executor_.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  void request(uint8_t command, uint8_t tid)
  {
    PostureCmd value;
    value.command = command;
    value.tid = tid;
    command_->publish(value);
  }

  void expectState(uint8_t expected, uint8_t tid)
  {
    ASSERT_TRUE(
      wait(
        [this, expected,
        tid]() {return state_.state == expected && state_.tid == tid;}));
  }

  void tunnel()
  {
    yaw_ = 0.0;
    request(PostureCmd::TUNNEL, 1);
    ASSERT_TRUE(wait([this]() {return fold_output_->last > 0.5;}));
    fold_ = kFolded;
    expectState(PostureState::TUNNEL_READY, 1);
  }

  void normal()
  {
    tunnel();
    request(PostureCmd::NORMAL, 2);
    expectState(PostureState::UNFOLDING, 2);
    fold_ = 0.0;
    expectState(PostureState::NORMAL_READY, 2);
    ASSERT_TRUE(
      wait([this]() {return std::abs(chassis_output_->last.angular.z - 0.7) < 1e-5;}));
  }

  void holdFor(double seconds)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    ASSERT_TRUE(wait([&deadline]() {return std::chrono::steady_clock::now() >= deadline;}));
  }

  void TearDown() override
  {
    if (node_) {
      executor_.remove_node(node_);
    }
    chassis_.reset();
    gimbal_.reset();
    node_.reset();
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rmoss_gz_base::ChassisController> chassis_;
  std::shared_ptr<rmoss_gz_base::GimbalController> gimbal_;
  std::shared_ptr<PostureActuator<geometry_msgs::msg::Twist>> chassis_output_;
  std::shared_ptr<PostureActuator<Gimbal>> small_output_, big_output_;
  std::shared_ptr<PostureActuator<double>> fold_output_;
  std::shared_ptr<rmoss_gz_base::DataSensor<Gimbal>> position_, velocity_, small_position_;
  std::shared_ptr<rmoss_gz_base::DataSensor<FoldState>> fold_position_;
  rclcpp::Publisher<PostureCmd>::SharedPtr command_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr navigation_;
  rclcpp::Subscription<PostureState>::SharedPtr state_sub_;
  rclcpp::Subscription<FoldState>::SharedPtr fold_state_sub_;
  FoldState fold_state_;
  PostureState state_;
  unsigned int states_{0};
  double yaw_{0}, yaw_velocity_{0}, fold_{0}, fold_velocity_{0};
  bool refresh_big_{true}, refresh_fold_{true};
};

TEST_F(PostureControl, TunnelAndNormalUseActualFeedbackWithoutGatingTranslation)
{
  yaw_ = 1.0;
  createControllers();
  ASSERT_TRUE(wait([this]() {return std::abs(chassis_output_->last.angular.z - 0.7) < 1e-5;}));
  request(PostureCmd::TUNNEL, 1);
  expectState(PostureState::CENTERING, 1);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  EXPECT_EQ(fold_output_->last, 0.0);
  EXPECT_LT(big_output_->last.yaw, 0.0);
  yaw_ = 0.0;
  yaw_velocity_ = 0.2;
  feedback();
  EXPECT_FALSE(gimbal_->is_big_yaw_centered());
  yaw_velocity_ = 0.0;
  ASSERT_TRUE(wait([this]() {return fold_output_->last > 0.5;}));
  fold_ = kFolded;
  fold_velocity_ = 0.2;
  expectState(PostureState::FOLDING, 1);
  fold_velocity_ = 0.0;
  expectState(PostureState::TUNNEL_READY, 1);
  geometry_msgs::msg::Twist navigation;
  navigation.linear.x = 0.4;
  navigation.linear.y = 0.2;
  navigation.angular.z = 9.0;
  ASSERT_TRUE(
    wait(
      [this, &navigation]() {
        navigation_->publish(navigation);
        return std::abs(chassis_output_->last.linear.x - 0.4) < 1e-5 &&
        std::abs(chassis_output_->last.linear.y - 0.2) < 1e-5 &&
        chassis_output_->last.angular.z == 0.0;
      }));
  request(PostureCmd::NORMAL, 2);
  expectState(PostureState::UNFOLDING, 2);
  EXPECT_LT(fold_output_->last, 0.0);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  fold_ = 0.0;
  fold_velocity_ = 0.2;
  expectState(PostureState::UNFOLDING, 2);
  fold_velocity_ = 0.0;
  expectState(PostureState::NORMAL_READY, 2);
  ASSERT_TRUE(
    wait(
      [this]() {
        return std::abs(chassis_output_->last.angular.z - 0.7) < 1e-5 &&
        std::abs(big_output_->last.yaw + 0.7) < 1e-5;
      }));
}

TEST_F(PostureControl, RepeatedRequestCannotRestartCenteringTimeoutOrRetryFault)
{
  yaw_ = 1.0;
  createControllers();
  request(PostureCmd::TUNNEL, 7);
  ASSERT_TRUE(
    wait(
      [this]() {
        request(PostureCmd::TUNNEL, 7);
        return state_.state == PostureState::FAULT && state_.tid == 7;
      }));
  EXPECT_EQ(state_.error_code, PostureState::CENTER_TIMEOUT);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  EXPECT_EQ(fold_output_->last, 0.0);
  yaw_ = 0.0;
  request(PostureCmd::TUNNEL, 7);
  expectState(PostureState::FAULT, 7);
  request(PostureCmd::TUNNEL, 8);
  expectState(PostureState::FOLDING, 8);
}

TEST_F(PostureControl, FoldTimeoutKeepsSpinOffAndDoesNotUnfold)
{
  createControllers();
  request(PostureCmd::TUNNEL, 1);
  expectState(PostureState::FOLDING, 1);
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(state_.error_code, PostureState::FOLD_TIMEOUT);
  EXPECT_EQ(fold_output_->last, 0.0);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
}

TEST_F(PostureControl, RequestWithMissingSensorsReportsFaultInsteadOfReady)
{
  createControllers();
  refresh_big_ = false;
  refresh_fold_ = false;
  holdFor(0.2);
  request(PostureCmd::TUNNEL, 1);
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(state_.error_code, PostureState::FEEDBACK_TIMEOUT);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  EXPECT_EQ(fold_output_->last, 0.0);
}

TEST_F(PostureControl, LostBigYawFeedbackCannotLeaveTunnelReadyOrRestoreSpin)
{
  createControllers();
  tunnel();
  refresh_big_ = false;
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(state_.error_code, PostureState::FEEDBACK_TIMEOUT);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  EXPECT_EQ(fold_output_->last, 0.0);
  EXPECT_EQ(fold_, kFolded);
}

TEST_F(PostureControl, PowerOffRequiresANewPostureRequestAfterPowerOn)
{
  createControllers();
  tunnel();
  chassis_->enable(false);
  gimbal_->enable_big_yaw(false);
  gimbal_->enable_fold(false);
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(state_.error_code, PostureState::POWER_DISABLED);
  gimbal_->enable_big_yaw(true);
  gimbal_->enable_fold(true);
  chassis_->enable(true);
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  request(PostureCmd::NORMAL, 2);
  expectState(PostureState::UNFOLDING, 2);
  fold_ = 0.0;
  expectState(PostureState::NORMAL_READY, 2);
}

TEST_F(PostureControl, NormalReadyVelocityTransientDoesNotStopSpinOrRestartMotion)
{
  createControllers();
  normal();
  fold_velocity_ = 0.06;
  // Exceed both the action timeout and holding timeout with a valid target angle.
  holdFor(0.6);
  EXPECT_EQ(state_.state, PostureState::NORMAL_READY);
  EXPECT_EQ(state_.error_code, PostureState::ERROR_NONE);
  EXPECT_EQ(fold_state_.state, FoldState::UNFOLDED);
  EXPECT_EQ(fold_state_.error_code, FoldState::ERROR_NONE);
  EXPECT_NEAR(chassis_output_->last.angular.z, 0.7, 1e-5);
  fold_velocity_ = 0.0;
  holdFor(0.15);
  EXPECT_EQ(state_.state, PostureState::NORMAL_READY);
}

TEST_F(PostureControl, TunnelReadyVelocityTransientDoesNotRestartMotion)
{
  createControllers();
  tunnel();
  fold_velocity_ = 0.2;
  holdFor(0.6);
  EXPECT_EQ(state_.state, PostureState::TUNNEL_READY);
  EXPECT_EQ(state_.error_code, PostureState::ERROR_NONE);
  EXPECT_EQ(fold_state_.state, FoldState::FOLDED);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
}

TEST_F(PostureControl, ShortAngleDeviationsKeepPidHoldingAndResetTheDeviationTimer)
{
  createControllers();
  normal();
  fold_ = 0.04;
  holdFor(0.12);
  EXPECT_LT(fold_output_->last, 0.0);
  EXPECT_EQ(state_.state, PostureState::NORMAL_READY);
  EXPECT_NEAR(chassis_output_->last.angular.z, 0.7, 1e-5);
  fold_ = 0.0;
  holdFor(0.12);
  fold_ = 0.04;
  holdFor(0.12);
  fold_ = 0.0;
  holdFor(0.4);
  EXPECT_EQ(state_.state, PostureState::NORMAL_READY);
  EXPECT_EQ(state_.error_code, PostureState::ERROR_NONE);
}

TEST_F(PostureControl, PersistentNormalAngleDeviationHasItsOwnErrorAndRequiresANewRequest)
{
  createControllers();
  normal();
  fold_ = 0.04;
  expectState(PostureState::FAULT, 2);
  EXPECT_EQ(state_.error_code, PostureState::POSTURE_DEVIATION);
  EXPECT_EQ(fold_state_.error_code, FoldState::POSTURE_DEVIATION);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  EXPECT_EQ(fold_output_->last, 0.0);
  fold_ = 0.0;
  holdFor(0.4);
  EXPECT_EQ(state_.state, PostureState::FAULT);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  request(PostureCmd::NORMAL, 2);
  holdFor(0.15);
  EXPECT_EQ(state_.state, PostureState::FAULT);
  request(PostureCmd::NORMAL, 3);
  expectState(PostureState::NORMAL_READY, 3);
  ASSERT_TRUE(wait([this]() {return std::abs(chassis_output_->last.angular.z - 0.7) < 1e-5;}));
}

TEST_F(PostureControl, PersistentTunnelAngleDeviationDoesNotRequestAnUnfold)
{
  createControllers();
  tunnel();
  fold_ = kFolded - 0.04;
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(state_.error_code, PostureState::POSTURE_DEVIATION);
  EXPECT_EQ(fold_state_.error_code, FoldState::POSTURE_DEVIATION);
  EXPECT_EQ(fold_output_->last, 0.0);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  EXPECT_GT(fold_, 1.5);
}

TEST_F(PostureControl, MissingFoldFeedbackAfterNormalReadyStillReportsFeedbackTimeout)
{
  createControllers();
  normal();
  refresh_fold_ = false;
  expectState(PostureState::FAULT, 2);
  EXPECT_EQ(state_.error_code, PostureState::FEEDBACK_TIMEOUT);
  EXPECT_EQ(fold_state_.error_code, FoldState::FEEDBACK_TIMEOUT);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  refresh_fold_ = true;
  holdFor(0.2);
  EXPECT_EQ(state_.state, PostureState::FAULT);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
}

TEST_F(PostureControl, UnfoldingStillRequiresSettledVelocityBeforeMotionTimeout)
{
  createControllers();
  fold_velocity_ = 0.06;
  feedback();
  request(PostureCmd::NORMAL, 1);
  expectState(PostureState::UNFOLDING, 1);
  EXPECT_EQ(chassis_output_->last.angular.z, 0.0);
  expectState(PostureState::FAULT, 1);
  EXPECT_EQ(state_.error_code, PostureState::FOLD_TIMEOUT);
  EXPECT_EQ(fold_state_.error_code, FoldState::MOTION_TIMEOUT);
}

TEST_F(PostureControl, ScanPausesThroughTunnelAndUnfoldingThenResumes)
{
  createControllers(true);
  ASSERT_TRUE(wait([this]() {return std::abs(big_output_->last.yaw + 0.5) < 1e-5;}));
  yaw_ = 0.3;
  request(PostureCmd::TUNNEL, 1);
  expectState(PostureState::CENTERING, 1);
  EXPECT_NEAR(big_output_->last.yaw, -0.6, 1e-5);
  yaw_ = 0.0;
  expectState(PostureState::FOLDING, 1);
  EXPECT_NEAR(big_output_->last.yaw, 0.0, 1e-5);
  fold_ = kFolded;
  expectState(PostureState::TUNNEL_READY, 1);
  EXPECT_NEAR(big_output_->last.yaw, 0.0, 1e-5);
  request(PostureCmd::NORMAL, 2);
  expectState(PostureState::UNFOLDING, 2);
  EXPECT_NEAR(big_output_->last.yaw, 0.0, 1e-5);
  fold_ = 0.0;
  expectState(PostureState::NORMAL_READY, 2);
  ASSERT_TRUE(
    wait(
      [this]() {
        return std::abs(big_output_->last.yaw + 0.5) < 1e-5 &&
        std::abs(chassis_output_->last.angular.z - 0.7) < 1e-5;
      }));
}

TEST_F(PostureControl, LatchedPostureFaultBlocksScanUntilANewNormalRequestSucceeds)
{
  createControllers(true);
  normal();
  ASSERT_TRUE(wait([this]() {return std::abs(big_output_->last.yaw + 0.5) < 1e-5;}));
  fold_ = 0.04;
  expectState(PostureState::FAULT, 2);
  EXPECT_NEAR(big_output_->last.yaw, 0.0, 1e-5);
  fold_ = 0.0;
  holdFor(0.4);
  EXPECT_EQ(state_.state, PostureState::FAULT);
  EXPECT_NEAR(big_output_->last.yaw, 0.0, 1e-5);
  request(PostureCmd::NORMAL, 3);
  expectState(PostureState::NORMAL_READY, 3);
  ASSERT_TRUE(wait([this]() {return std::abs(big_output_->last.yaw + 0.5) < 1e-5;}));
}

TEST_F(PostureControl, SameTidWithDifferentCommandRemainsANewPostureRequest)
{
  createControllers();
  tunnel();
  // Keep request id matching separate from the controller's internal command memory.
  request(PostureCmd::NORMAL, 1);
  expectState(PostureState::UNFOLDING, 1);
  fold_ = 0.0;
  expectState(PostureState::NORMAL_READY, 1);
  ASSERT_TRUE(
    wait([this]() {return std::abs(chassis_output_->last.angular.z - 0.7) < 1e-5;}));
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
