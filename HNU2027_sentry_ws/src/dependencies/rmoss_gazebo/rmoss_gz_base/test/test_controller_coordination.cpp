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
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rmoss_gz_base/chassis_controller.hpp"
#include "rmoss_gz_base/gimbal_controller.hpp"

namespace
{

template<class T>
class RecordingActuator : public rmoss_gz_base::Actuator<T>
{
public:
  void set(const T & value) override {last = value; ++samples;}
  T last;
  unsigned int samples{0};
};

class ControllerCoordination : public ::testing::Test
{
protected:
  using Gimbal = rmoss_interfaces::msg::Gimbal;

  void createControllers(
    bool lower_controller_spin_control = false, double timeout = 0.3, double limit = 10.0,
    bool scan_enabled = false, double scan_speed = 0.0)
  {
    static unsigned int sequence = 0;
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("chassis_controller.follow_yaw", false),
        rclcpp::Parameter("chassis_controller.command_timeout", timeout),
        rclcpp::Parameter(
          "chassis_controller.lower_controller_spin_control", lower_controller_spin_control),
        rclcpp::Parameter("chassis_controller.spin_speed", 0.7),
        rclcpp::Parameter("gimbal_controller.big_yaw.center_pid.p", 2.0),
        rclcpp::Parameter("gimbal_controller.big_yaw.max_velocity", limit),
        rclcpp::Parameter("gimbal_controller.big_yaw.scan.enabled", scan_enabled),
        rclcpp::Parameter("gimbal_controller.big_yaw.scan.speed", scan_speed),
        rclcpp::Parameter("gimbal_controller.big_yaw.feedback_timeout", 0.08),
        rclcpp::Parameter("gimbal_controller.big_yaw.command_timeout", 0.08)});
    node_ = std::make_shared<rclcpp::Node>(
      "controller_coordination_" + std::to_string(sequence++), options);
    chassis_output_ = std::make_shared<RecordingActuator<geometry_msgs::msg::Twist>>();
    small_output_ = std::make_shared<RecordingActuator<Gimbal>>();
    big_output_ = std::make_shared<RecordingActuator<Gimbal>>();
    position_ = std::make_shared<rmoss_gz_base::DataSensor<Gimbal>>();
    velocity_ = std::make_shared<rmoss_gz_base::DataSensor<Gimbal>>();
    small_position_ = std::make_shared<rmoss_gz_base::DataSensor<Gimbal>>();
    gimbal_ = std::make_shared<rmoss_gz_base::GimbalController>(
      node_, small_output_, small_position_, "gimbal_controller",
      big_output_, position_, velocity_);
    chassis_ = std::make_shared<rmoss_gz_base::ChassisController>(
      node_, chassis_output_, position_);
    chassis_->set_yaw_rate_callback(
      [this](double rate) {gimbal_->set_chassis_yaw_rate(rate);});
    command_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    executor_.add_node(node_);
    ASSERT_TRUE(wait([this]() {return command_pub_->get_subscription_count() > 0;}));
    feedback(0.0, 0.0);
    small_position_->update(Gimbal(), node_->now());
  }

  bool wait(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }

  void feedback(double angle, double rate)
  {
    Gimbal position, velocity;
    position.yaw = angle;
    velocity.yaw = rate;
    position_->update(position, node_->now());
    velocity_->update(velocity, node_->now());
  }

  bool outputs(double x, double y, double rotation, double big_yaw)
  {
    const auto & command = chassis_output_->last;
    return chassis_output_->samples > 0 && big_output_->samples > 0 &&
           std::abs(command.linear.x - x) < 1e-5 &&
           std::abs(command.linear.y - y) < 1e-5 &&
           std::abs(command.angular.z - rotation) < 1e-5 &&
           std::abs(big_output_->last.yaw - big_yaw) < 1e-5;
  }

  void command(double x, double y, double rotation, double expected_rotation)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = x;
    msg.linear.y = y;
    msg.angular.z = rotation;
    ASSERT_TRUE(
      wait(
        [this, &msg, x, y, expected_rotation]() {
          command_pub_->publish(msg);
          return outputs(x, y, expected_rotation, -expected_rotation);
        }));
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
  std::shared_ptr<RecordingActuator<geometry_msgs::msg::Twist>> chassis_output_;
  std::shared_ptr<RecordingActuator<Gimbal>> small_output_, big_output_;
  std::shared_ptr<rmoss_gz_base::DataSensor<Gimbal>> position_, velocity_, small_position_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
};

TEST_F(ControllerCoordination, SpinSwitchDoesNotGateNavigationTranslation)
{
  createControllers();
  command(0.4, 0.2, 0.1, 0.1);
  chassis_->set_spin_enabled(false);
  command(0.4, 0.2, 2.0, 0.0);
  chassis_->set_spin_enabled(true);
  command(0.4, 0.2, -2.0, 0.7);
}

TEST_F(ControllerCoordination, LocalSpinContinuesAfterNavigationTranslationTimesOut)
{
  createControllers(true, 0.08);
  command(0.4, 0.2, -2.0, 0.7);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.7);}));
}

TEST_F(ControllerCoordination, PowerOffStopsLocalSpinAndDiscardsOldTranslation)
{
  createControllers(true);
  command(0.4, 0.2, 1.0, 0.7);
  chassis_->enable(false);
  gimbal_->enable_big_yaw(false);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.0, 0.0);}));
  geometry_msgs::msg::Twist ignored;
  ignored.linear.x = 9.0;
  command_pub_->publish(ignored);
  executor_.spin_some();
  gimbal_->enable_big_yaw(true);
  chassis_->enable(true);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.7);}));
}

TEST_F(ControllerCoordination, SmallGimbalDisableDoesNotDisableBigYawCompensation)
{
  createControllers();
  gimbal_->enable(false);
  command(0.2, 0.0, -0.3, -0.3);
  EXPECT_EQ(small_output_->last.yaw, 0.0);
  EXPECT_EQ(small_output_->last.pitch, 0.0);
}

TEST_F(ControllerCoordination, CenteringUsesShortestAngleAndChecksPositionAndVelocity)
{
  createControllers();
  chassis_->set_spin_enabled(false);
  gimbal_->set_big_yaw_centering(true);
  feedback(2 * M_PI - 0.2, 0.0);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(2 * M_PI - 0.2, 0.0);
        return std::abs(big_output_->last.yaw - 0.4) < 1e-5;
      }));
  EXPECT_FALSE(gimbal_->is_big_yaw_centered());
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(2 * M_PI + 0.2, 0.0);
        return std::abs(big_output_->last.yaw + 0.4) < 1e-5;
      }));
  feedback(0.01, 0.2);
  EXPECT_FALSE(gimbal_->is_big_yaw_centered());
  feedback(0.01, 0.01);
  EXPECT_TRUE(gimbal_->is_big_yaw_centered());
  gimbal_->set_big_yaw_centering(false);
  EXPECT_FALSE(gimbal_->is_big_yaw_centered());
}

TEST_F(ControllerCoordination, StaleCenterFeedbackStopsTheJointAndClearsReadiness)
{
  createControllers();
  gimbal_->set_big_yaw_centering(true);
  feedback(0.2, 0.0);
  ASSERT_TRUE(wait([this]() {return big_output_->last.yaw < -0.1;}));
  ASSERT_TRUE(
    wait([this]() {return big_output_->last.yaw == 0.0 && !gimbal_->is_big_yaw_centered();}));
}

TEST_F(ControllerCoordination, MissingVelocityFeedbackCannotConfirmCentering)
{
  createControllers();
  gimbal_->set_big_yaw_centering(true);
  ASSERT_TRUE(
    wait(
      [this]() {
        Gimbal position;
        position_->update(position, node_->now());
        return big_output_->samples > 10 && big_output_->last.yaw == 0.0 &&
        !gimbal_->is_big_yaw_centered();
      }));
}

TEST_F(ControllerCoordination, MissingChassisRateUpdatesStopCompensation)
{
  createControllers(true);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.7);}));
  chassis_->set_yaw_rate_callback({});
  ASSERT_TRUE(
    wait(
      [this]() {
        gimbal_->set_chassis_yaw_rate(std::numeric_limits<double>::quiet_NaN());
        return chassis_output_->last.angular.z == 0.7 && big_output_->last.yaw == 0.0;
      }));
}

TEST_F(ControllerCoordination, BigYawVelocityLimitDoesNotChangeChassisVelocity)
{
  createControllers(true, 0.3, 0.4);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.4);}));
}

TEST_F(ControllerCoordination, DisabledScanPreservesOriginalCompensation)
{
  createControllers(true, 0.3, 10.0, false, 0.5);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.7);}));
}

TEST_F(ControllerCoordination, ZeroScanPreservesOriginalCompensation)
{
  createControllers(true, 0.3, 10.0, true, 0.0);
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.7);}));
}

TEST_F(ControllerCoordination, PositiveScanAddsToCompensationAndPreservesTranslation)
{
  createControllers(true, 0.3, 10.0, true, 0.2);
  geometry_msgs::msg::Twist msg;
  msg.linear.x = 0.4;
  msg.linear.y = 0.2;
  ASSERT_TRUE(
    wait(
      [this, &msg]() {
        feedback(0.0, 0.0);
        command_pub_->publish(msg);
        return outputs(0.4, 0.2, 0.7, -0.5);
      }));
}

TEST_F(ControllerCoordination, NegativeScanChangesDirectionAndRespectsCombinedLimit)
{
  createControllers(true, 0.3, 0.8, true, -0.5);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.0, 0.0);
        return outputs(0.0, 0.0, 0.7, -0.8);
      }));
}

TEST_F(ControllerCoordination, StoppedChassisAllowsPlatformScan)
{
  createControllers(true, 0.3, 10.0, true, 0.2);
  chassis_->set_spin_enabled(false);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.0, 0.0);
        return outputs(0.0, 0.0, 0.0, 0.2);
      }));
}

TEST_F(ControllerCoordination, CenteringOverridesScanAndReleaseResumesIt)
{
  createControllers(true, 0.3, 10.0, true, 0.2);
  chassis_->set_spin_enabled(false);
  gimbal_->set_big_yaw_centering(true);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.2, 0.0);
        return std::abs(big_output_->last.yaw + 0.4) < 1e-5;
      }));
  gimbal_->set_big_yaw_centering(false);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.2, 0.0);
        return outputs(0.0, 0.0, 0.0, 0.2);
      }));
}

TEST_F(ControllerCoordination, StaleEncoderFeedbackRemovesOnlyTheScanAddition)
{
  createControllers(true, 0.3, 10.0, true, 0.2);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.0, 0.0);
        return outputs(0.0, 0.0, 0.7, -0.5);
      }));
  ASSERT_TRUE(wait([this]() {return outputs(0.0, 0.0, 0.7, -0.7);}));
}

TEST_F(ControllerCoordination, MissingChassisUpdatesStopCompensationAndScan)
{
  createControllers(true, 0.3, 10.0, true, 0.2);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.0, 0.0);
        return outputs(0.0, 0.0, 0.7, -0.5);
      }));
  chassis_.reset();
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.0, 0.0);
        return big_output_->last.yaw == 0.0;
      }));
}

TEST_F(ControllerCoordination, BigYawDisableOverridesScan)
{
  createControllers(true, 0.3, 10.0, true, 0.2);
  ASSERT_TRUE(
    wait(
      [this]() {
        feedback(0.0, 0.0);
        return outputs(0.0, 0.0, 0.7, -0.5);
      }));
  gimbal_->enable_big_yaw(false);
  ASSERT_TRUE(wait([this]() {return big_output_->last.yaw == 0.0;}));
}

TEST(GimbalScanParameters, RejectsNonfiniteAndOutOfRangeSpeeds)
{
  for (const double speed : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), 10.1, -10.1})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("gimbal_controller.big_yaw.scan.enabled", true),
        rclcpp::Parameter("gimbal_controller.big_yaw.scan.speed", speed)});
    auto node = std::make_shared<rclcpp::Node>("invalid_scan_parameters", options);
    auto actuator = std::make_shared<RecordingActuator<rmoss_interfaces::msg::Gimbal>>();
    auto position = std::make_shared<rmoss_gz_base::DataSensor<rmoss_interfaces::msg::Gimbal>>();
    auto velocity = std::make_shared<rmoss_gz_base::DataSensor<rmoss_interfaces::msg::Gimbal>>();
    EXPECT_THROW(
      rmoss_gz_base::GimbalController(
        node, nullptr, nullptr, "gimbal_controller", actuator, position, velocity),
      std::invalid_argument);
  }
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
