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
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "gtest/gtest.h"
#include "ignition/msgs/model.pb.h"
#include "ignition/msgs/double.pb.h"
#include "ignition/msgs/twist.pb.h"
#include "ignition/transport/Node.hh"
#include "rclcpp/rclcpp.hpp"
#include "rmoss_gz_base/gz_gimbal_encoder.hpp"
#include "rmoss_gz_base/rmua19_robot_base_node.hpp"
#include "rmoss_interfaces/msg/chassis_cmd.hpp"

namespace
{

constexpr double kPi = 3.14159265358979323846;
// The original rmoss_interfaces/Gimbal feedback stores angles as float32.
constexpr double kTolerance = 1e-6;

bool waitUntil(const std::function<bool()> & condition, double timeout = 8.0)
{
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(timeout);
  while (std::chrono::steady_clock::now() < deadline) {
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}

void addJoint(
  ignition::msgs::Model & model, const std::string & name, double position, double velocity)
{
  auto * joint = model.add_joint();
  joint->set_name(name);
  joint->mutable_axis1()->set_position(position);
  joint->mutable_axis1()->set_velocity(velocity);
}

std::string uniqueName()
{
  static std::atomic<unsigned int> counter{0};
  return "chassis_parameter_test_" + std::to_string(counter++);
}

class EncoderParameters : public ::testing::Test
{
protected:
  void createEncoder(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    const auto name = uniqueName();
    topic_ = "/" + name + "/joint_state";
    rclcpp::NodeOptions options;
    options.parameter_overrides(overrides);
    node_ = std::make_shared<rclcpp::Node>(name, options);
    subscriber_ = std::make_shared<ignition::transport::Node>();
    encoder_ = std::make_unique<rmoss_gz_base::IgnGimbalEncoder>(node_, subscriber_, topic_);
    encoder_->get_position_sensor()->add_callback(
      [this](const rmoss_interfaces::msg::Gimbal & value, const rclcpp::Time &) {
        std::lock_guard<std::mutex> lock(mutex_);
        position_ = value;
      });
    encoder_->get_velocity_sensor()->add_callback(
      [this](const rmoss_interfaces::msg::Gimbal & value, const rclcpp::Time &) {
        std::lock_guard<std::mutex> lock(mutex_);
        velocity_ = value;
        ++samples_;
      });
    encoder_->enable(true);
    publisher_ = publisher_node_.Advertise<ignition::msgs::Model>(topic_);
  }

  void expectFeedback(
    const ignition::msgs::Model & model,
    double yaw, double yaw_velocity, double pitch, double pitch_velocity)
  {
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          publisher_.Publish(model);
          std::lock_guard<std::mutex> lock(mutex_);
          return samples_ > 0 && std::abs(position_.yaw - yaw) < kTolerance &&
          std::abs(velocity_.yaw - yaw_velocity) < kTolerance &&
          std::abs(position_.pitch - pitch) < kTolerance &&
          std::abs(velocity_.pitch - pitch_velocity) < kTolerance;
        })) << "Encoder did not produce the expected position and velocity feedback";
  }

  void TearDown() override
  {
    if (subscriber_) {
      subscriber_->Unsubscribe(topic_);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    encoder_.reset();
    subscriber_.reset();
    node_.reset();
  }

  rclcpp::Node::SharedPtr node_;
  ignition::transport::Node publisher_node_;
  std::shared_ptr<ignition::transport::Node> subscriber_;
  ignition::transport::Node::Publisher publisher_;
  std::unique_ptr<rmoss_gz_base::IgnGimbalEncoder> encoder_;
  std::string topic_;
  std::mutex mutex_;
  rmoss_interfaces::msg::Gimbal position_;
  rmoss_interfaces::msg::Gimbal velocity_;
  unsigned int samples_{0};
};

TEST_F(EncoderParameters, DefaultNamesPreserveLegacyYawAndPitchSums)
{
  createEncoder();
  ignition::msgs::Model feedback;
  addJoint(feedback, "gimbal_yaw_odom_joint", 0.2, 0.3);
  addJoint(feedback, "gimbal_yaw_joint", 0.4, 0.5);
  addJoint(feedback, "gimbal_pitch_odom_joint", 0.1, 0.2);
  addJoint(feedback, "gimbal_pitch_joint", 0.3, 0.4);
  addJoint(feedback, "big_yaw", 1.5, 1.0);
  expectFeedback(feedback, 0.6, 0.8, 0.4, 0.6);
}

TEST_F(EncoderParameters, ConfiguredBigYawIgnoresLegacyAndSmallYawJoints)
{
  createEncoder(
    {rclcpp::Parameter(
        "gimbal_encoder.yaw_joint_names", std::vector<std::string>{"big_yaw"})});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.7, 0.9);
  addJoint(feedback, "gimbal_yaw_joint", 1.0, 2.0);
  addJoint(feedback, "gimbal_yaw_odom_joint", 0.4, 0.5);
  addJoint(feedback, "small_yaw", 0.2, 0.3);
  addJoint(feedback, "fold_roll", 1.5, 0.6);
  addJoint(feedback, "big_yaw_extra", 2.0, 3.0);
  addJoint(feedback, "gimbal_pitch_joint", 0.1, 0.2);
  expectFeedback(feedback, 0.7, 0.9, 0.1, 0.2);
}

TEST_F(EncoderParameters, ModelScopedJointNamesAreSupported)
{
  createEncoder(
    {rclcpp::Parameter(
        "gimbal_encoder.yaw_joint_names", std::vector<std::string>{"big_yaw"})});
  ignition::msgs::Model feedback;
  addJoint(feedback, "test_robot::big_yaw", -0.4, 0.2);
  expectFeedback(feedback, -0.4, 0.2, 0.0, 0.0);
}

TEST_F(EncoderParameters, MultipleConfiguredJointsStillSumFeedback)
{
  createEncoder(
    {rclcpp::Parameter(
        "gimbal_encoder.yaw_joint_names", std::vector<std::string>{"yaw_a", "yaw_b"})});
  ignition::msgs::Model feedback;
  addJoint(feedback, "yaw_a", 0.2, 0.4);
  addJoint(feedback, "yaw_b", -0.1, 0.3);
  addJoint(feedback, "big_yaw", 2.0, 4.0);
  expectFeedback(feedback, 0.1, 0.7, 0.0, 0.0);
}

TEST_F(EncoderParameters, MissingOrInvalidConfiguredYawDoesNotPublishZeroFeedback)
{
  createEncoder(
    {rclcpp::Parameter(
        "gimbal_encoder.yaw_joint_names", std::vector<std::string>{"big_yaw"})});
  for (int mode = 0; mode < 3; ++mode) {
    ignition::msgs::Model invalid;
    if (mode == 0) {
      addJoint(invalid, "small_yaw", 0.0, 0.0);
    } else if (mode == 1) {
      invalid.add_joint()->set_name("big_yaw");
    } else {
      addJoint(invalid, "big_yaw", std::numeric_limits<double>::quiet_NaN(), 0.0);
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          publisher_.Publish(invalid);
          return std::chrono::steady_clock::now() >= deadline;
        }));
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_EQ(samples_, 0u);
  }
  ignition::msgs::Model valid;
  addJoint(valid, "big_yaw", 0.2, 0.3);
  expectFeedback(valid, 0.2, 0.3, 0.0, 0.0);
}

TEST_F(EncoderParameters, EmptyJointConfigurationIsRejected)
{
  for (const auto & names :
    std::vector<std::vector<std::string>>{{}, {""}, {"big_yaw", ""}})
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("gimbal_encoder.yaw_joint_names", names)});
    auto node = std::make_shared<rclcpp::Node>(uniqueName(), options);
    auto transport = std::make_shared<ignition::transport::Node>();
    EXPECT_THROW(
      rmoss_gz_base::IgnGimbalEncoder(node, transport, "/unused/joint_state"),
      std::invalid_argument);
  }
}

class BaseParameters : public ::testing::Test
{
protected:
  void createBase(
    bool override_topic, bool override_joint_names,
    const std::vector<rclcpp::Parameter> & module_parameters = {})
  {
    robot_ = uniqueName();
    default_topic_ = "/" + robot_ + "/cmd_vel";
    output_topic_ = override_topic ? "/model/" + robot_ + "/cmd_vel" : default_topic_;
    joint_topic_ = "/world/test_world/model/" + robot_ + "/joint_state";
    big_yaw_topic_ = "/" + robot_ + "/compensation_velocity";

    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/" + robot_});
    std::vector<rclcpp::Parameter> parameters{
      rclcpp::Parameter("robot_name", robot_),
      rclcpp::Parameter("world_name", "test_world"),
      rclcpp::Parameter("gz_topics.big_yaw_cmd", big_yaw_topic_),
      rclcpp::Parameter("chassis_controller.follow_yaw", false)};
    if (override_topic) {
      parameters.emplace_back("gz_topics.chassis_cmd", output_topic_);
    }
    if (override_joint_names) {
      parameters.emplace_back(
        "gimbal_encoder.yaw_joint_names", std::vector<std::string>{"big_yaw"});
    }
    parameters.insert(parameters.end(), module_parameters.begin(), module_parameters.end());
    options.parameter_overrides(parameters);

    // Exercise the real PB node, controllers and Gazebo actuator on isolated transports.
    base_ = std::make_shared<rmoss_gz_base::Rmua19RobotBaseNode>(options);
    driver_ = std::make_shared<rclcpp::Node>(robot_ + "_driver");
    command_pub_ = driver_->create_publisher<geometry_msgs::msg::Twist>(
      "/" + robot_ + "/cmd_vel", 10);
    executor_.add_node(base_->get_node_base_interface());
    executor_.add_node(driver_);
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Twist>(
        output_topic_, [this](const ignition::msgs::Twist & message) {
          std::lock_guard<std::mutex> lock(mutex_);
          received_ = message;
          ++samples_;
        }));
    if (override_topic) {
      ASSERT_TRUE(
        transport_.Subscribe<ignition::msgs::Twist>(
          default_topic_, [this](const ignition::msgs::Twist &) {
            ++default_samples_;
          }));
    }
    ASSERT_TRUE(
      transport_.Subscribe<ignition::msgs::Double>(
        big_yaw_topic_, [this](const ignition::msgs::Double & message) {
          std::lock_guard<std::mutex> lock(mutex_);
          big_yaw_velocity_ = message.data();
          ++big_yaw_samples_;
        }));
    joint_pub_ = transport_.Advertise<ignition::msgs::Model>(joint_topic_);
  }

  void expectModuleInterfaces(bool chassis, bool gimbal, bool shooter)
  {
    // Power remains available for the modules that are present.
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          return driver_->count_subscribers("/referee_system/" + robot_ + "/enable_power") == 1;
        }));
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          const auto prefix = "/" + robot_ + "/";
          return driver_->count_subscribers(prefix + "cmd_vel") == (chassis ? 1u : 0u) &&
          driver_->count_subscribers(prefix + "robot_base/chassis_cmd") ==
          (chassis ? 1u : 0u) &&
          driver_->count_subscribers(prefix + "robot_base/gimbal_cmd") ==
          (gimbal ? 1u : 0u) &&
          driver_->count_subscribers(prefix + "cmd_gimbal_joint") == (gimbal ? 1u : 0u) &&
          driver_->count_publishers(prefix + "robot_base/gimbal_state") ==
          (gimbal ? 1u : 0u) &&
          driver_->count_subscribers(prefix + "robot_base/shoot_cmd") ==
          (shooter ? 1u : 0u) &&
          driver_->count_subscribers(prefix + "cmd_shoot") == (shooter ? 1u : 0u) &&
          driver_->count_subscribers("/referee_system/" + robot_ + "/robot_status") ==
          (shooter ? 1u : 0u);
        })) << "ROS interfaces do not match the selected modules";
  }

  void exerciseRefereeCallbacks()
  {
    auto power = std::make_shared<std_msgs::msg::Bool>();
    power->data = false;
    base_->enable_power_cb(power);
    power->data = true;
    base_->enable_power_cb(power);
    base_->robot_status_cb(std::make_shared<rmoss_interfaces::msg::RobotStatus>());
  }

  void expectCommand(
    const ignition::msgs::Model & joints,
    double vx, double vy, double wz,
    double expected_x, double expected_y)
  {
    geometry_msgs::msg::Twist command;
    command.linear.x = vx;
    command.linear.y = vy;
    command.angular.z = wz;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      samples_ = 0;
    }
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          joint_pub_.Publish(joints);
          command_pub_->publish(command);
          executor_.spin_some();
          std::lock_guard<std::mutex> lock(mutex_);
          return samples_ > 0 && std::abs(received_.linear().x() - expected_x) < kTolerance &&
          std::abs(received_.linear().y() - expected_y) < kTolerance &&
          std::abs(received_.angular().z() - wz) < kTolerance;
        })) << "PB node did not send the expected command to the configured Gazebo topic";
  }

  void expectStopped(double timeout = 2.0)
  {
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          executor_.spin_some();
          std::lock_guard<std::mutex> lock(mutex_);
          return samples_ > 0 && std::abs(received_.linear().x()) < kTolerance &&
          std::abs(received_.linear().y()) < kTolerance &&
          std::abs(received_.angular().z()) < kTolerance;
        }, timeout)) << "PB chassis did not stop after its command timed out";
  }

  void expectBigYaw(double velocity)
  {
    ASSERT_TRUE(
      waitUntil(
        [&]() {
          executor_.spin_some();
          std::lock_guard<std::mutex> lock(mutex_);
          return big_yaw_samples_ > 0 &&
          std::abs(big_yaw_velocity_ - velocity) < kTolerance;
        })) << "Big yaw did not receive the expected compensation velocity";
  }

  void TearDown() override
  {
    if (base_) {
      geometry_msgs::msg::Twist stop;
      for (int i = 0; i < 5; ++i) {
        command_pub_->publish(stop);
        executor_.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      executor_.remove_node(base_->get_node_base_interface());
      executor_.remove_node(driver_);
      // Feedback publication has stopped; let the final transport callback finish.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      transport_.Unsubscribe(output_topic_);
      transport_.Unsubscribe(big_yaw_topic_);
      if (output_topic_ != default_topic_) {
        transport_.Unsubscribe(default_topic_);
      }
      base_.reset();
      command_pub_.reset();
      driver_.reset();
    }
  }

  std::string robot_;
  std::string default_topic_;
  std::string output_topic_;
  std::string joint_topic_;
  std::string big_yaw_topic_;
  std::shared_ptr<rmoss_gz_base::Rmua19RobotBaseNode> base_;
  rclcpp::Node::SharedPtr driver_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher joint_pub_;
  std::mutex mutex_;
  ignition::msgs::Twist received_;
  unsigned int samples_{0};
  unsigned int big_yaw_samples_{0};
  double big_yaw_velocity_{0};
  std::atomic<unsigned int> default_samples_{0};
};

TEST_F(BaseParameters, DefaultsPreserveLegacyOutputTopicAndYawConversion)
{
  createBase(false, false);
  expectModuleInterfaces(true, true, true);
  ignition::msgs::Model feedback;
  addJoint(feedback, "gimbal_yaw_joint", 0.2, 0.0);
  addJoint(feedback, "gimbal_yaw_odom_joint", 0.3, 0.0);
  addJoint(feedback, "big_yaw", 1.5, 0.0);
  expectCommand(
    feedback, 0.8, 0.2, 0.4,
    0.8 * std::cos(0.5) - 0.2 * std::sin(0.5),
    0.8 * std::sin(0.5) + 0.2 * std::cos(0.5));
}

TEST_F(BaseParameters, ConfiguredTopicAndBigYawUseExistingCoordinateConversion)
{
  createBase(true, true);
  for (const double angle : {0.0, kPi / 2.0, -kPi / 2.0}) {
    SCOPED_TRACE(angle);
    ignition::msgs::Model feedback;
    addJoint(feedback, "big_yaw", angle, 0.0);
    addJoint(feedback, "small_yaw", 0.4, 0.0);
    addJoint(feedback, "gimbal_yaw_joint", 0.7, 0.0);
    expectCommand(feedback, 1.0, 0.0, 0.2, std::cos(angle), std::sin(angle));
  }
  EXPECT_EQ(default_samples_.load(), 0u);
}

TEST_F(BaseParameters, ChassisOnlyKeepsBigYawConversionWithOtherModulesDisabled)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.chassis", true),
      rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false)});
  expectModuleInterfaces(true, false, false);
  exerciseRefereeCallbacks();
  expectModuleInterfaces(true, false, false);
  for (const double angle : {0.0, kPi / 2.0, -kPi / 2.0}) {
    SCOPED_TRACE(angle);
    ignition::msgs::Model feedback;
    addJoint(feedback, "big_yaw", angle, 0.0);
    expectCommand(feedback, 1.0, 0.0, 0.2, std::cos(angle), std::sin(angle));
  }
}

TEST_F(BaseParameters, AllModulesCanBeOmittedWithoutPowerRecreatingThem)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.chassis", false),
      rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false)});
  expectModuleInterfaces(false, false, false);
  exerciseRefereeCallbacks();
  geometry_msgs::msg::Twist command;
  command.linear.x = 1.0;
  for (int i = 0; i < 10; ++i) {
    command_pub_->publish(command);
    executor_.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  expectModuleInterfaces(false, false, false);
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(samples_, 0u);
}

TEST_F(BaseParameters, GimbalCanRunWithoutChassisOrShooter)
{
  createBase(
    true, false,
    {rclcpp::Parameter("modules.chassis", false),
      rclcpp::Parameter("modules.gimbal", true),
      rclcpp::Parameter("modules.shooter", false)});
  expectModuleInterfaces(false, true, false);
  exerciseRefereeCallbacks();
  expectModuleInterfaces(false, true, false);
}

TEST_F(BaseParameters, ShooterCanRunWithoutChassisOrGimbal)
{
  createBase(
    true, false,
    {rclcpp::Parameter("modules.chassis", false),
      rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", true)});
  expectModuleInterfaces(false, false, true);
  exerciseRefereeCallbacks();
  expectModuleInterfaces(false, false, true);
}

TEST_F(BaseParameters, CommandTimeoutStopsTranslationAndRotationAndAllowsResume)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("chassis_controller.command_timeout", 0.15)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", kPi / 2.0, 0.0);
  expectCommand(feedback, 1.0, 0.0, 0.2, 0.0, 1.0);
  expectStopped();
  expectCommand(feedback, 0.0, 0.5, -0.3, -0.5, 0.0);
}

TEST_F(BaseParameters, LegacyChassisCommandAlsoUsesTheTimeout)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("chassis_controller.command_timeout", 0.15)});
  auto publisher = driver_->create_publisher<rmoss_interfaces::msg::ChassisCmd>(
    "/" + robot_ + "/robot_base/chassis_cmd", 10);
  rmoss_interfaces::msg::ChassisCmd command;
  command.type = command.VELOCITY;
  command.twist.linear.x = 0.4;
  command.twist.angular.z = 0.2;
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        publisher->publish(command);
        executor_.spin_some();
        std::lock_guard<std::mutex> lock(mutex_);
        return samples_ > 0 && std::abs(received_.linear().x() - 0.4) < kTolerance &&
        std::abs(received_.angular().z() - 0.2) < kTolerance;
      }));
  expectStopped();
}

TEST_F(BaseParameters, DefaultZeroTimeoutPreservesTheLastCommand)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.0, 0.0);
  expectCommand(feedback, 0.4, 0.2, 0.1, 0.4, 0.2);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(400);
  while (std::chrono::steady_clock::now() < deadline) {
    executor_.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_NEAR(received_.linear().x(), 0.4, kTolerance);
  EXPECT_NEAR(received_.linear().y(), 0.2, kTolerance);
  EXPECT_NEAR(received_.angular().z(), 0.1, kTolerance);
}

TEST_F(BaseParameters, NonfiniteCommandsDoNotRefreshTheTimeout)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("chassis_controller.command_timeout", 0.15)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.0, 0.0);
  expectCommand(feedback, 0.4, 0.2, 0.1, 0.4, 0.2);
  geometry_msgs::msg::Twist invalid;
  invalid.linear.x = std::numeric_limits<double>::quiet_NaN();
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        command_pub_->publish(invalid);
        executor_.spin_some();
        std::lock_guard<std::mutex> lock(mutex_);
        return samples_ > 0 && received_.linear().x() == 0.0 &&
        received_.linear().y() == 0.0 && received_.angular().z() == 0.0;
      }, 2.0));
}

TEST_F(BaseParameters, InvalidCommandTimeoutIsRejected)
{
  for (const double timeout : {-0.1, std::numeric_limits<double>::infinity()}) {
    SCOPED_TRACE(timeout);
    rclcpp::NodeOptions options;
    options.parameter_overrides(
      {rclcpp::Parameter("robot_name", uniqueName()),
        rclcpp::Parameter("modules.gimbal", false),
        rclcpp::Parameter("modules.shooter", false),
        rclcpp::Parameter("chassis_controller.command_timeout", timeout)});
    EXPECT_THROW(rmoss_gz_base::Rmua19RobotBaseNode{options}, std::invalid_argument);
  }
}


TEST_F(BaseParameters, BigYawCompensatesBothDirectionsWithoutChangingTranslation)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", true),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", kPi / 2.0, 0.0);
  addJoint(feedback, "small_yaw", 0.8, 0.0);
  for (const double velocity : {0.4, -0.8, 0.0}) {
    SCOPED_TRACE(velocity);
    expectCommand(feedback, 0.5, 0.2, velocity, -0.2, 0.5);
    expectBigYaw(-velocity);
  }
}

TEST_F(BaseParameters, BigYawCompensatesFinalFollowModeVelocity)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", true),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true),
      rclcpp::Parameter("chassis_controller.follow_yaw_pid.p", 2.0),
      rclcpp::Parameter("chassis_controller.follow_yaw_pid.i", 0.0),
      rclcpp::Parameter("chassis_controller.follow_yaw_pid.d", 0.0)});
  auto publisher = driver_->create_publisher<rmoss_interfaces::msg::ChassisCmd>(
    "/" + robot_ + "/robot_base/chassis_cmd", 10);
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.25, 0.0);
  rmoss_interfaces::msg::ChassisCmd command;
  command.type = command.FOLLOW_GIMBAL;
  command.twist.angular.z = 5.0;
  ASSERT_TRUE(
    waitUntil(
      [&]() {
        joint_pub_.Publish(feedback);
        publisher->publish(command);
        executor_.spin_some();
        std::lock_guard<std::mutex> lock(mutex_);
        return samples_ > 0 && big_yaw_samples_ > 0 &&
        std::abs(received_.angular().z()) > 0.1 &&
        std::abs(received_.angular().z()) < 1.0 &&
        std::abs(received_.angular().z() + big_yaw_velocity_) < kTolerance;
      })) << "Compensation must use the final follow PID output, not the incoming angular field";
}

TEST_F(BaseParameters, BigYawTimeoutStopsBothOutputsAndAllowsResume)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", true),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true),
      rclcpp::Parameter("chassis_controller.command_timeout", 0.2)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.0, 0.0);
  expectCommand(feedback, 0.4, 0.0, 0.7, 0.4, 0.0);
  expectBigYaw(-0.7);
  expectStopped();
  expectBigYaw(0.0);
  expectCommand(feedback, 0.0, 0.3, -0.5, 0.0, 0.3);
  expectBigYaw(0.5);
}

TEST_F(BaseParameters, BigYawPowerOffStopsBothOutputsAndAllowsResume)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", true),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.0, 0.0);
  expectCommand(feedback, 0.4, 0.0, 0.7, 0.4, 0.0);
  expectBigYaw(-0.7);
  auto power = std::make_shared<std_msgs::msg::Bool>();
  power->data = false;
  base_->enable_power_cb(power);
  expectStopped();
  expectBigYaw(0.0);
  power->data = true;
  base_->enable_power_cb(power);
  expectCommand(feedback, 0.0, 0.0, -0.6, 0.0, 0.0);
  expectBigYaw(0.6);
}

TEST_F(BaseParameters, DisabledCompensationPreservesLegacyOutputs)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false)});
  ignition::msgs::Model feedback;
  addJoint(feedback, "big_yaw", 0.0, 0.0);
  expectCommand(feedback, 0.4, 0.0, 0.7, 0.4, 0.0);
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(big_yaw_samples_, 0u);
}

TEST_F(BaseParameters, OmittedChassisDoesNotCreateBigYawCompensation)
{
  createBase(
    true, true,
    {rclcpp::Parameter("modules.chassis", false),
      rclcpp::Parameter("modules.gimbal", false),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true)});
  expectModuleInterfaces(false, false, false);
  exerciseRefereeCallbacks();
  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ(big_yaw_samples_, 0u);
}

TEST_F(BaseParameters, EmptyEnabledBigYawTopicIsRejected)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter("robot_name", uniqueName()),
      rclcpp::Parameter("modules.gimbal", true),
      rclcpp::Parameter("modules.shooter", false),
      rclcpp::Parameter("gimbal_controller.big_yaw_compensation", true),
      rclcpp::Parameter("gz_topics.big_yaw_cmd", "")});
  EXPECT_THROW(rmoss_gz_base::Rmua19RobotBaseNode{options}, std::invalid_argument);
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
