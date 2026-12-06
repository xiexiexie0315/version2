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

#include "rmoss_gz_base/gimbal_controller.hpp"

#include <memory>
#include <string>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rmoss_gz_base
{

GimbalController::GimbalController(
  rclcpp::Node::SharedPtr node,
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor,
  const std::string & controller_name,
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_actuator,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_position_sensor,
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_velocity_sensor)
: node_(node), gimbal_vel_actuator_(gimbal_vel_actuator), gimbal_pos_sensor_(gimbal_pos_sensor),
  big_yaw_actuator_(big_yaw_actuator), big_yaw_position_sensor_(big_yaw_position_sensor),
  big_yaw_velocity_sensor_(big_yaw_velocity_sensor)
{
  // parameter
  declare_pid_parameter(node_, controller_name + ".pitch_pid");
  declare_pid_parameter(node_, controller_name + ".yaw_pid");
  get_pid_parameter(node_, controller_name + ".pitch_pid", picth_pid_param_);
  get_pid_parameter(node_, controller_name + ".yaw_pid", yaw_pid_param_);
  set_pitch_pid(picth_pid_param_);
  set_yaw_pid(yaw_pid_param_);
  max_yaw_velocity_ = node_->declare_parameter<double>(
    controller_name + ".max_yaw_velocity", 0.0);
  max_pitch_velocity_ = node_->declare_parameter<double>(
    controller_name + ".max_pitch_velocity", 0.0);
  feedback_timeout_ = node_->declare_parameter<double>(
    controller_name + ".feedback_timeout", 0.0);
  for (const auto value : {max_yaw_velocity_, max_pitch_velocity_, feedback_timeout_}) {
    if (!std::isfinite(value) || value < 0) {
      throw std::invalid_argument(controller_name + " limits must be finite and nonnegative");
    }
  }
  // sensor callback
  gimbal_pos_sensor->add_callback(
    [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time & /*stamp*/) {
      if (!std::isfinite(data.yaw) || !std::isfinite(data.pitch)) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (!feedback_ready_) {
        // Hold the measured startup attitude until an explicit target is received.
        if (!yaw_target_received_) {
          target_yaw_ = data.yaw;
        }
        if (!pitch_target_received_) {
          target_pitch_ = data.pitch;
        }
      }
      cur_yaw_ = data.yaw;
      cur_pitch_ = data.pitch;
      feedback_stamp_ = std::chrono::steady_clock::now();
      feedback_ready_ = true;
    });
  if (big_yaw_actuator_) {
    if (!big_yaw_position_sensor_ || !big_yaw_velocity_sensor_) {
      throw std::invalid_argument("Big yaw control requires position and velocity sensors");
    }
    const auto name = controller_name + ".big_yaw";
    big_yaw_max_velocity_ = node_->declare_parameter<double>(name + ".max_velocity", 10.0);
    big_yaw_position_tolerance_ = node_->declare_parameter<double>(
      name + ".position_tolerance", 0.02);
    big_yaw_velocity_tolerance_ = node_->declare_parameter<double>(
      name + ".velocity_tolerance", 0.05);
    big_yaw_feedback_timeout_ = node_->declare_parameter<double>(name + ".feedback_timeout", 0.3);
    big_yaw_command_timeout_ = node_->declare_parameter<double>(name + ".command_timeout", 0.3);
    for (const auto value : {big_yaw_max_velocity_, big_yaw_position_tolerance_,
        big_yaw_velocity_tolerance_, big_yaw_feedback_timeout_, big_yaw_command_timeout_})
    {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument(name + " limits and timeouts must be finite and positive");
      }
    }
    declare_pid_parameter(node_, name + ".center_pid");
    get_pid_parameter(node_, name + ".center_pid", big_yaw_pid_param_);
    big_yaw_pid_.Init(
      big_yaw_pid_param_.p, big_yaw_pid_param_.i, big_yaw_pid_param_.d,
      big_yaw_pid_param_.imax, big_yaw_pid_param_.imin, big_yaw_pid_param_.cmdmax,
      big_yaw_pid_param_.cmdmin, big_yaw_pid_param_.offset);
    big_yaw_position_sensor_->add_callback(
      [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time &) {
        if (!std::isfinite(data.yaw)) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        big_yaw_position_ = std::remainder(data.yaw, 2 * M_PI);
        big_yaw_position_stamp_ = std::chrono::steady_clock::now();
        big_yaw_position_ready_ = true;
      });
    big_yaw_velocity_sensor_->add_callback(
      [this](const rmoss_interfaces::msg::Gimbal & data, const rclcpp::Time &) {
        if (!std::isfinite(data.yaw)) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        big_yaw_velocity_ = data.yaw;
        big_yaw_velocity_stamp_ = std::chrono::steady_clock::now();
        big_yaw_velocity_ready_ = true;
      });
  }
  // ros pub and sub
  using namespace std::placeholders;
  auto rmoss_gimbal_cmd_topic = "robot_base/gimbal_cmd";
  auto rmoss_gimbal_state_topic = "robot_base/gimbal_state";
  auto gimbal_joint_cmd_topic = "cmd_gimbal_joint";
  rmoss_gimbal_state_pub_ = node_->create_publisher<rmoss_interfaces::msg::Gimbal>(
    rmoss_gimbal_state_topic, 10);
  rmoss_gimbal_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::GimbalCmd>(
    rmoss_gimbal_cmd_topic, 10, std::bind(&GimbalController::gimbal_cb, this, _1));
  ros_gimbal_cmd_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    gimbal_joint_cmd_topic, 10, std::bind(&GimbalController::gimbal_joint_cb, this, _1));
  // timer
  int pid_rate = 100;
  pid_period_ = std::chrono::milliseconds(1000 / pid_rate);
  controller_timer_ = node_->create_wall_timer(
    pid_period_,
    std::bind(&GimbalController::update, this));
  int publish_rate = 10;
  gimbal_state_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(1000 / publish_rate),
    std::bind(&GimbalController::gimbal_state_timer_cb, this));
}

void GimbalController::update()
{
  std::lock_guard<std::mutex> lock(mutex_);
  update_big_yaw();
  rmoss_interfaces::msg::Gimbal cmd;
  if (!enabled_ || !feedback_ready_ ||
    (feedback_timeout_ > 0 &&
    std::chrono::duration<double>(
      std::chrono::steady_clock::now() - feedback_stamp_).count() > feedback_timeout_))
  {
    picth_pid_.Reset();
    yaw_pid_.Reset();
    gimbal_vel_actuator_->set(cmd);
    return;
  }
  // pid for pitch
  double pitch_err = cur_pitch_ - target_pitch_;
  cmd.pitch = picth_pid_.Update(pitch_err, pid_period_);
  // pid for yaw
  double yaw_err = cur_yaw_ - target_yaw_;
  cmd.yaw = yaw_pid_.Update(yaw_err, pid_period_);
  // Zero means no additional limit, preserving the original PB controller defaults.
  if (max_pitch_velocity_ > 0) {
    cmd.pitch = std::clamp<double>(cmd.pitch, -max_pitch_velocity_, max_pitch_velocity_);
  }
  if (max_yaw_velocity_ > 0) {
    cmd.yaw = std::clamp<double>(cmd.yaw, -max_yaw_velocity_, max_yaw_velocity_);
  }
  // set CMD
  gimbal_vel_actuator_->set(cmd);
}

bool GimbalController::big_yaw_feedback_fresh()
{
  const auto now = std::chrono::steady_clock::now();
  return big_yaw_position_ready_ && big_yaw_velocity_ready_ &&
         std::chrono::duration<double>(now - big_yaw_position_stamp_).count() <=
         big_yaw_feedback_timeout_ &&
         std::chrono::duration<double>(now - big_yaw_velocity_stamp_).count() <=
         big_yaw_feedback_timeout_;
}

void GimbalController::update_big_yaw()
{
  if (!big_yaw_actuator_) {
    return;
  }
  rmoss_interfaces::msg::Gimbal cmd;
  if (!big_yaw_enabled_) {
    big_yaw_pid_.Reset();
  } else if (big_yaw_centering_) {
    if (big_yaw_feedback_fresh()) {
      cmd.yaw = big_yaw_pid_.Update(big_yaw_position_, pid_period_);
    } else {
      big_yaw_pid_.Reset();
    }
  } else {
    const auto age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - chassis_yaw_rate_stamp_).count();
    if (chassis_yaw_rate_ready_ && age <= big_yaw_command_timeout_) {
      // Feed forward the final chassis output, independently of small yaw and pitch.
      cmd.yaw = -chassis_yaw_rate_;
    }
  }
  cmd.yaw = std::clamp<double>(cmd.yaw, -big_yaw_max_velocity_, big_yaw_max_velocity_);
  big_yaw_actuator_->set(cmd);
}

void GimbalController::set_chassis_yaw_rate(double velocity)
{
  if (!std::isfinite(velocity)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  chassis_yaw_rate_ = velocity;
  chassis_yaw_rate_stamp_ = std::chrono::steady_clock::now();
  chassis_yaw_rate_ready_ = true;
}

void GimbalController::set_big_yaw_centering(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (big_yaw_centering_ != enable) {
    big_yaw_centering_ = enable;
    big_yaw_pid_.Reset();
    if (big_yaw_actuator_) {
      big_yaw_actuator_->set(rmoss_interfaces::msg::Gimbal());
    }
  }
}

bool GimbalController::is_big_yaw_centered()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return big_yaw_actuator_ && big_yaw_enabled_ && big_yaw_centering_ &&
         big_yaw_feedback_fresh() &&
         std::abs(big_yaw_position_) <= big_yaw_position_tolerance_ &&
         std::abs(big_yaw_velocity_) <= big_yaw_velocity_tolerance_;
}

void GimbalController::enable_big_yaw(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (big_yaw_enabled_ == enable) {
    return;
  }
  big_yaw_enabled_ = enable;
  chassis_yaw_rate_ready_ = false;
  big_yaw_pid_.Reset();
  if (!enable && big_yaw_actuator_) {
    big_yaw_actuator_->set(rmoss_interfaces::msg::Gimbal());
  }
}

void GimbalController::gimbal_state_timer_cb()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!feedback_ready_) {
    return;
  }
  rmoss_interfaces::msg::Gimbal gimbal_pos;
  gimbal_pos.pitch = cur_pitch_;
  gimbal_pos.yaw = cur_yaw_;
  rmoss_gimbal_state_pub_->publish(gimbal_pos);
}

void GimbalController::gimbal_joint_cb(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // Using ABSOLUTE_ANGLE
  if (msg->name.size() != msg->position.size()) {
    RCLCPP_ERROR(
      node_->get_logger(), "JointState message name and position arrays are of different sizes");
    return;
  }
  if (!std::all_of(
      msg->position.begin(), msg->position.end(),
      [](double value) {return std::isfinite(value);}))
  {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    return;
  }
  // These are PB command names; physical joint topics are selected by the base node.
  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (msg->name[i] == "gimbal_pitch_joint") {
      target_pitch_ = msg->position[i];
      pitch_target_received_ = true;
    } else if (msg->name[i] == "gimbal_yaw_joint") {
      target_yaw_ = msg->position[i];
      yaw_target_received_ = true;
    }
  }
  // limitation for pitch
  target_pitch_ = std::clamp(target_pitch_, -1.0, 1.0);
}

void GimbalController::gimbal_cb(const rmoss_interfaces::msg::GimbalCmd::SharedPtr msg)
{
  if (!std::isfinite(msg->position.yaw) || !std::isfinite(msg->position.pitch)) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    return;
  }
  // for pitch
  if (msg->pitch_type == msg->ABSOLUTE_ANGLE) {
    target_pitch_ = msg->position.pitch;
    pitch_target_received_ = true;
  } else if (msg->pitch_type == msg->RELATIVE_ANGLE) {
    if (feedback_ready_) {
      target_pitch_ = cur_pitch_ + msg->position.pitch;
      pitch_target_received_ = true;
    }
  } else {
    RCLCPP_WARN(node_->get_logger(), "pitch cmd type[%d] isn't supported!", msg->pitch_type);
  }
  // limitation for pitch
  target_pitch_ = std::min(target_pitch_, 1.0);
  target_pitch_ = std::max(target_pitch_, -1.0);
  // for yaw
  if (msg->yaw_type == msg->ABSOLUTE_ANGLE) {
    target_yaw_ = msg->position.yaw;
    yaw_target_received_ = true;
  } else if (msg->yaw_type == msg->RELATIVE_ANGLE) {
    if (feedback_ready_) {
      target_yaw_ = cur_yaw_ + msg->position.yaw;
      yaw_target_received_ = true;
    }
  } else {
    RCLCPP_WARN(node_->get_logger(), "yaw cmd type[%d] isn't supported!", msg->yaw_type);
  }
}

void GimbalController::set_yaw_pid(struct PidParam pid_param)
{
  yaw_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}
void GimbalController::set_pitch_pid(struct PidParam pid_param)
{
  picth_pid_.Init(
    pid_param.p, pid_param.i, pid_param.d, pid_param.imax,
    pid_param.imin, pid_param.cmdmax, pid_param.cmdmin, pid_param.offset);
}

void GimbalController::enable(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (enabled_ == enable) {
    return;
  }
  enabled_ = enable;
  picth_pid_.Reset();
  yaw_pid_.Reset();
  // Resume by holding the current attitude, without replaying pre-fold targets.
  target_pitch_ = cur_pitch_;
  target_yaw_ = cur_yaw_;
  pitch_target_received_ = false;
  yaw_target_received_ = false;
  if (!enable) {
    gimbal_vel_actuator_->set(rmoss_interfaces::msg::Gimbal());
  }
}

void GimbalController::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  target_pitch_ = 0;
  target_yaw_ = 0;
  pitch_target_received_ = true;
  yaw_target_received_ = true;
  picth_pid_.Reset();
  yaw_pid_.Reset();
}

}  // namespace rmoss_gz_base
