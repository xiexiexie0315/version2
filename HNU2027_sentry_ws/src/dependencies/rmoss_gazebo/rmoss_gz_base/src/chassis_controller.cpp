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
#include "rmoss_gz_base/chassis_controller.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>


namespace rmoss_gz_base
{
ChassisController::ChassisController(
  rclcpp::Node::SharedPtr node,
  Actuator<geometry_msgs::msg::Twist>::SharedPtr chassis_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_encoder,
  const std::string & controller_name)
: node_(node), chassis_actuator_(chassis_actuator), gimbal_encoder_(gimbal_encoder)
{
  node_->declare_parameter(controller_name + ".follow_yaw", follow_mode_flag_);
  node_->get_parameter(controller_name + ".follow_yaw", follow_mode_flag_);
  declare_pid_parameter(node_, controller_name + ".follow_yaw_pid");
  get_pid_parameter(node_, controller_name + ".follow_yaw_pid", chassis_pid_param_);
  set_chassis_pid(chassis_pid_param_);
  command_timeout_ = node_->declare_parameter<double>(controller_name + ".command_timeout", 0.0);
  if (!std::isfinite(command_timeout_) || command_timeout_ < 0.0) {
    throw std::invalid_argument(
            controller_name +
            ".command_timeout must be finite and nonnegative");
  }
  lower_controller_spin_control_ = node_->declare_parameter<bool>(
    controller_name + ".lower_controller_spin_control", false);
  spin_speed_ = node_->declare_parameter<double>(controller_name + ".spin_speed", 3.14);
  if (!std::isfinite(spin_speed_)) {
    throw std::invalid_argument(controller_name + ".spin_speed must be finite");
  }
  // sensor data
  gimbal_encoder_->add_callback(
    [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time & /*stamp*/) {
      if (!std::isfinite(data.yaw)) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      cur_yaw_ = std::remainder(data.yaw, 2 * M_PI);
    });
  // ros sub
  using namespace std::placeholders;
  ros_chassis_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::ChassisCmd>(
    "robot_base/chassis_cmd", 10, std::bind(&ChassisController::chassis_cb, this, _1));
  ros_cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10, std::bind(&ChassisController::cmd_vel_cb, this, _1));
  // timer and set_parameters callback
  auto period = std::chrono::milliseconds(10);
  controller_timer_ = node_->create_wall_timer(
    period, std::bind(&ChassisController::update, this));
}

void ChassisController::update()
{
  std::lock_guard<std::mutex> lock(mutex_);
  static const auto DT = std::chrono::milliseconds(10);
  geometry_msgs::msg::Twist result_vel;

  if (!enabled_) {
    publish_command(result_vel);
    return;
  }

  const bool timed_out = command_timeout_ > 0.0 &&
    (!command_received_ ||
    std::chrono::steady_clock::now() - last_command_time_ >
    std::chrono::duration<double>(command_timeout_));
  if (timed_out) {
    target_vel_ = geometry_msgs::msg::Twist();
    command_received_ = false;
    chassis_pid_.Reset();
  } else if (follow_mode_flag_ && !lower_controller_spin_control_) {
    // Preserve the original PB follow mode.
    result_vel.linear = target_vel_.linear;
    result_vel.angular.z = chassis_pid_.Update(-cur_yaw_, DT);
  } else {
    result_vel.angular.z = target_vel_.angular.z;
    result_vel.linear.x = target_vel_.linear.x * std::cos(-cur_yaw_) + target_vel_.linear.y *
      std::sin(-cur_yaw_);
    result_vel.linear.y = -target_vel_.linear.x * std::sin(-cur_yaw_) + target_vel_.linear.y *
      std::cos(-cur_yaw_);
  }
  // Navigation timeout clears translation; locally managed spin is independent.
  if (lower_controller_spin_control_) {
    result_vel.angular.z = spin_enabled_ ? spin_speed_ : 0.0;
  }
  publish_command(result_vel);
}

void ChassisController::publish_command(const geometry_msgs::msg::Twist & command)
{
  chassis_actuator_->set(command);
  if (yaw_rate_callback_) {
    yaw_rate_callback_(command.angular.z);
  }
}

void ChassisController::chassis_cb(const rmoss_interfaces::msg::ChassisCmd::SharedPtr msg)
{
  if (!std::isfinite(msg->twist.linear.x) || !std::isfinite(msg->twist.linear.y) ||
    !std::isfinite(msg->twist.angular.z))
  {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    return;
  }
  if (msg->type == msg->VELOCITY) {
    target_vel_ = msg->twist;
    follow_mode_flag_ = false;
  } else if (msg->type == msg->FOLLOW_GIMBAL) {
    target_vel_.linear.x = msg->twist.linear.x;
    target_vel_.linear.y = msg->twist.linear.y;
    if (!follow_mode_flag_) {
      follow_mode_flag_ = true;
      chassis_pid_.Reset();
    }
  } else {
    RCLCPP_WARN(node_->get_logger(), "chassis type[%d] isn't supported!", msg->type);
    return;
  }
  last_command_time_ = std::chrono::steady_clock::now();
  command_received_ = true;
}

void ChassisController::cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
    !std::isfinite(msg->angular.z))
  {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    return;
  }
  target_vel_ = *msg;
  follow_mode_flag_ = false;
  last_command_time_ = std::chrono::steady_clock::now();
  command_received_ = true;
}

void ChassisController::set_chassis_pid(PidParam pid_param)
{
  chassis_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}

void ChassisController::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  target_vel_ = geometry_msgs::msg::Twist();
  command_received_ = false;
  chassis_pid_.Reset();
}

void ChassisController::enable(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (enabled_ == enable) {
    return;
  }
  enabled_ = enable;
  target_vel_ = geometry_msgs::msg::Twist();
  command_received_ = false;
  chassis_pid_.Reset();
  if (!enable) {
    publish_command(geometry_msgs::msg::Twist());
  }
}

void ChassisController::set_spin_enabled(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  lower_controller_spin_control_ = true;
  spin_enabled_ = enable;
  chassis_pid_.Reset();
}

void ChassisController::set_yaw_rate_callback(std::function<void(double)> callback)
{
  std::lock_guard<std::mutex> lock(mutex_);
  yaw_rate_callback_ = callback;
}

}  // namespace rmoss_gz_base
