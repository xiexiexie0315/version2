// Copyright 2021 RoboMaster-OSS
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

#include "rmoss_gz_base/rmua19_robot_base_node.hpp"

#include <thread>
#include <memory>
#include <string>
#include <stdexcept>

namespace rmoss_gz_base
{

Rmua19RobotBaseNode::Rmua19RobotBaseNode(const rclcpp::NodeOptions & options)
{
  node_ = std::make_shared<rclcpp::Node>("robot_base", options);
  gz_node_ = std::make_shared<ignition::transport::Node>();
  // parameters
  std::string world_name, robot_name;
  bool use_odometry = false;
  node_->declare_parameter("world_name", "default");
  node_->declare_parameter("robot_name", "red_standard_robot1");
  node_->declare_parameter("use_odometry", use_odometry);
  node_->get_parameter("robot_name", robot_name);
  node_->get_parameter("world_name", world_name);
  node_->get_parameter("use_odometry", use_odometry);
  // Module selection is applied at startup; defaults preserve the original PB base.
  const bool enable_chassis = node_->declare_parameter<bool>("modules.chassis", true);
  const bool enable_gimbal = node_->declare_parameter<bool>("modules.gimbal", true);
  const bool enable_shooter = node_->declare_parameter<bool>("modules.shooter", true);
  const bool enable_fold = node_->declare_parameter<bool>("modules.fold", false);
  const bool compensate_big_yaw = node_->declare_parameter<bool>(
    "gimbal_controller.big_yaw_compensation", false);
  is_red_ = (robot_name.find("blue") == std::string::npos);
  // ign topic string
  node_->declare_parameter<std::string>(
    "gz_topics.chassis_cmd", "/" + robot_name + "/cmd_vel");
  std::string gz_chassis_cmd_topic;
  node_->get_parameter("gz_topics.chassis_cmd", gz_chassis_cmd_topic);
  const auto gz_pitch_cmd_topic = node_->declare_parameter<std::string>(
    "gz_topics.gimbal_pitch_cmd", "/model/" + robot_name + "/joint/gimbal_pitch_joint/cmd_vel");
  const auto gz_yaw_cmd_topic = node_->declare_parameter<std::string>(
    "gz_topics.gimbal_yaw_cmd", "/model/" + robot_name + "/joint/gimbal_yaw_joint/cmd_vel");
  std::string gz_joint_state_topic = "/world/" + world_name + "/model/" + robot_name +
    "/joint_state";
  const auto gz_gimbal_imu_topic = node_->declare_parameter<std::string>(
    "gz_topics.gimbal_imu", "/world/" + world_name + "/model/" + robot_name +
    "/link/gimbal_pitch/sensor/gimbal_imu/imu");
  std::string gz_light_bar_cmd_topic = "/" + robot_name + "/color/set_state";
  // Chassis conversion still needs encoder feedback when gimbal control is disabled.
  if (enable_chassis) {
    chassis_actuator_ = std::make_shared<rmoss_gz_base::IgnChassisActuator>(
      node_, gz_node_, gz_chassis_cmd_topic);
    gz_gimbal_encoder_ = std::make_shared<rmoss_gz_base::IgnGimbalEncoder>(
      node_, gz_node_, gz_joint_state_topic);
    chassis_controller_ = std::make_shared<rmoss_gz_base::ChassisController>(
      node_, chassis_actuator_, gz_gimbal_encoder_->get_position_sensor(),
      "chassis_controller");
  }
  if (enable_fold) {
    const auto gz_fold_cmd_topic = node_->declare_parameter<std::string>(
      "gz_topics.fold_cmd", "/model/" + robot_name + "/joint/fold_roll/cmd_vel");
    fold_vel_actuator_ = std::make_shared<rmoss_gz_base::IgnFoldActuator>(
      node_, gz_node_, gz_fold_cmd_topic);
    gz_fold_encoder_ = std::make_shared<rmoss_gz_base::IgnFoldEncoder>(
      node_, gz_node_, gz_joint_state_topic);
  }
  if (enable_gimbal) {
    if (compensate_big_yaw && !gz_gimbal_encoder_) {
      gz_gimbal_encoder_ = std::make_shared<rmoss_gz_base::IgnGimbalEncoder>(
        node_, gz_node_, gz_joint_state_topic);
    }
    if (compensate_big_yaw) {
      const auto gz_big_yaw_cmd_topic = node_->declare_parameter<std::string>(
        "gz_topics.big_yaw_cmd", "/model/" + robot_name + "/joint/big_yaw/cmd_vel");
      if (gz_big_yaw_cmd_topic.empty()) {
        throw std::invalid_argument("gz_topics.big_yaw_cmd must not be empty");
      }
      big_yaw_vel_actuator_ = std::make_shared<rmoss_gz_base::IgnGimbalActuator>(
        node_, gz_node_, "", gz_big_yaw_cmd_topic);
    }
    gimbal_vel_actuator_ = std::make_shared<rmoss_gz_base::IgnGimbalActuator>(
      node_, gz_node_, gz_pitch_cmd_topic, gz_yaw_cmd_topic);
    gz_gimbal_imu_ = std::make_shared<rmoss_gz_base::IgnGimbalImu>(
      node_, gz_node_, gz_gimbal_imu_topic);
  }
  // The gimbal controller also owns folding when the aiming axes are omitted.
  if (enable_gimbal || enable_fold) {
    gimbal_controller_ = std::make_shared<rmoss_gz_base::GimbalController>(
      node_, gimbal_vel_actuator_,
      gz_gimbal_imu_ ? gz_gimbal_imu_->get_position_sensor() : nullptr,
      "gimbal_controller", big_yaw_vel_actuator_,
      big_yaw_vel_actuator_ ? gz_gimbal_encoder_->get_position_sensor() : nullptr,
      big_yaw_vel_actuator_ ? gz_gimbal_encoder_->get_velocity_sensor() : nullptr,
      fold_vel_actuator_,
      gz_fold_encoder_ ? gz_fold_encoder_->get_state_sensor() : nullptr);
    if (chassis_controller_) {
      std::weak_ptr<rmoss_gz_base::ChassisController> chassis = chassis_controller_;
      gimbal_controller_->set_spin_callback(
        [chassis](bool enabled) {
          if (auto controller = chassis.lock()) {
            controller->set_spin_enabled(enabled);
          }
        });
    }
    if (chassis_controller_ && big_yaw_vel_actuator_) {
      std::weak_ptr<rmoss_gz_base::GimbalController> gimbal = gimbal_controller_;
      chassis_controller_->set_yaw_rate_callback(
        [gimbal](double velocity) {
          if (auto controller = gimbal.lock()) {
            controller->set_chassis_yaw_rate(velocity);
          }
        });
    }
  }
  if (enable_shooter) {
    shoot_actuator_ = std::make_shared<rmoss_gz_base::IgnShootActuator>(
      node_, gz_node_, robot_name, "small_shooter");
    shooter_controller_ = std::make_shared<rmoss_gz_base::ShooterController>(
      node_, shoot_actuator_, "small_shooter_controller");
  }
  gz_light_bar_cmd_ = std::make_shared<rmoss_gz_base::IgnLightBarCmd>(
    gz_node_, gz_light_bar_cmd_topic);
  // odometry
  if (use_odometry) {
    gz_chassis_odometry_ = std::make_shared<rmoss_gz_base::IgnOdometry>(
      node_, gz_node_, "/" + robot_name + "/odometry");
    odometry_publisher_ = std::make_shared<rmoss_gz_base::OdometryPublisher>(
      node_, gz_chassis_odometry_->get_odometry_sensor());
  }
  //
  using namespace std::placeholders;
  if (shoot_actuator_) {
    std::string robot_status_topic = "/referee_system/" + robot_name + "/robot_status";
    robot_status_sub_ = node_->create_subscription<rmoss_interfaces::msg::RobotStatus>(
      robot_status_topic, 10, std::bind(&Rmua19RobotBaseNode::robot_status_cb, this, _1));
  }
  std::string enable_power_topic = "/referee_system/" + robot_name + "/enable_power";
  enable_power_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
    enable_power_topic, 10, std::bind(&Rmua19RobotBaseNode::enable_power_cb, this, _1));
  // enable actuator and sensor
  if (chassis_actuator_) {
    chassis_actuator_->enable(true);
  }
  if (gz_gimbal_encoder_) {
    gz_gimbal_encoder_->enable(true);
  }
  if (big_yaw_vel_actuator_) {
    big_yaw_vel_actuator_->enable(true);
  }
  if (gimbal_vel_actuator_) {
    gimbal_vel_actuator_->enable(true);
    gz_gimbal_imu_->enable(true);
  }
  if (fold_vel_actuator_) {
    fold_vel_actuator_->enable(true);
    gz_fold_encoder_->enable(true);
  }
  if (shoot_actuator_) {
    shoot_actuator_->enable(true);
  }
  if (use_odometry) {
    gz_chassis_odometry_->enable(true);
  }
}

void Rmua19RobotBaseNode::robot_status_cb(
  const rmoss_interfaces::msg::RobotStatus::SharedPtr msg)
{
  if (!shoot_actuator_) {
    return;
  }
  int remain_num = msg->total_projectiles - msg->used_projectiles;
  if (remain_num < 0) {
    remain_num = 0;
  }
  shoot_actuator_->update_remain_num(remain_num);
}

void Rmua19RobotBaseNode::enable_power_cb(const std_msgs::msg::Bool::SharedPtr msg)
{
  // Only touch modules that were created; power-on does not enable omitted modules.
  if (chassis_actuator_) {
    chassis_controller_->enable(msg->data);
    chassis_actuator_->enable(msg->data);
  }
  if (big_yaw_vel_actuator_) {
    gimbal_controller_->enable_big_yaw(msg->data);
    big_yaw_vel_actuator_->enable(msg->data);
  }
  if (gimbal_vel_actuator_) {
    gimbal_vel_actuator_->enable(msg->data);
  }
  if (fold_vel_actuator_) {
    gimbal_controller_->enable_fold(msg->data);
    fold_vel_actuator_->enable(msg->data);
  }
  if (shoot_actuator_) {
    shoot_actuator_->enable(msg->data);
  }
  if (msg->data) {
    // enable power
    if (is_red_) {
      gz_light_bar_cmd_->set_state(1);
    } else {
      gz_light_bar_cmd_->set_state(2);
    }
  } else {
    // disable power
    gz_light_bar_cmd_->set_state(0);
  }
}

}  // namespace rmoss_gz_base

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmoss_gz_base::Rmua19RobotBaseNode)
