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
#include <limits>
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
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_velocity_sensor,
  Actuator<double>::SharedPtr fold_vel_actuator,
  Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_sensor)
: node_(node), gimbal_vel_actuator_(gimbal_vel_actuator), gimbal_pos_sensor_(gimbal_pos_sensor),
  big_yaw_actuator_(big_yaw_actuator), big_yaw_position_sensor_(big_yaw_position_sensor),
  big_yaw_velocity_sensor_(big_yaw_velocity_sensor),
  fold_vel_actuator_(fold_vel_actuator), fold_state_sensor_(fold_state_sensor)
{
  if (static_cast<bool>(gimbal_vel_actuator_) != static_cast<bool>(gimbal_pos_sensor_) ||
    static_cast<bool>(fold_vel_actuator_) != static_cast<bool>(fold_state_sensor_))
  {
    throw std::invalid_argument("Gimbal and fold actuators require their matching sensors");
  }
  posture_enabled_ = node_->declare_parameter<bool>(controller_name + ".posture.enabled", false);
  if (posture_enabled_ && (!fold_vel_actuator_ || !big_yaw_actuator_)) {
    throw std::invalid_argument("Unified posture control requires folding and big yaw");
  }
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
  if (gimbal_pos_sensor_) {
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
  }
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
    big_yaw_scan_enabled_ = node_->declare_parameter<bool>(name + ".scan.enabled", false);
    big_yaw_scan_speed_ = node_->declare_parameter<double>(name + ".scan.speed", 0.0);
    if (!std::isfinite(big_yaw_scan_speed_) ||
      std::abs(big_yaw_scan_speed_) > big_yaw_max_velocity_)
    {
      throw std::invalid_argument(name + ".scan.speed must be finite and within max_velocity");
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
  if (fold_vel_actuator_) {
    initialize_fold(controller_name + ".fold");
  }
  if (posture_enabled_) {
    initialize_posture(controller_name + ".posture");
  }
  if (gimbal_vel_actuator_) {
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
  }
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
  {
    std::lock_guard<std::mutex> lock(mutex_);
    update_fold();
    update_posture();
    update_big_yaw();
    update_aiming();
  }
  // Do not hold the gimbal mutex while calling back into the chassis controller.
  dispatch_spin_command();
}

void GimbalController::update_aiming()
{
  if (!gimbal_vel_actuator_) {
    return;
  }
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
      const bool normal_posture = !posture_enabled_ || !posture_command_received_ ||
        posture_state_.state == posture_state_.NORMAL_READY;
      // Centering has priority; scanning resumes only in normal posture.
      // Keep the original compensation when scanning is disabled or feedback is stale.
      if (big_yaw_scan_enabled_ && normal_posture && big_yaw_feedback_fresh()) {
        cmd.yaw += big_yaw_scan_speed_;
      }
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
  return big_yaw_centered();
}

bool GimbalController::big_yaw_centered()
{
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
  publish_fold_state();
  publish_posture_state();
  if (!rmoss_gimbal_state_pub_ || !feedback_ready_) {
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
  set_aiming_enabled(enable);
}

void GimbalController::set_aiming_enabled(bool enable)
{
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
  if (!enable && gimbal_vel_actuator_) {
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

void GimbalController::initialize_fold(const std::string & controller_name)
{
  const auto parameter = [this, &controller_name](const std::string & name, double value) {
      return node_->declare_parameter<double>(controller_name + "." + name, value);
    };
  unfolded_position_ = parameter("unfolded_position", 0.0);
  folded_position_ = parameter("folded_position", 1.57079633);
  fold_lower_limit_ = parameter("lower_limit", 0.0);
  fold_upper_limit_ = parameter("upper_limit", 1.57079633);
  fold_max_velocity_ = parameter("max_velocity", 1.0);
  fold_position_tolerance_ = parameter("position_tolerance", 0.02);
  fold_velocity_tolerance_ = parameter("velocity_tolerance", 0.05);
  fold_feedback_timeout_ = parameter("feedback_timeout", 0.3);
  fold_motion_timeout_ = parameter("motion_timeout", 8.0);
  fold_hold_deviation_timeout_ = parameter("hold_deviation_timeout", 0.3);
  for (const double value :
    {unfolded_position_, folded_position_, fold_lower_limit_, fold_upper_limit_, fold_max_velocity_,
      fold_position_tolerance_, fold_velocity_tolerance_, fold_feedback_timeout_,
      fold_motion_timeout_, fold_hold_deviation_timeout_})
  {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(controller_name + " parameters must be finite");
    }
  }
  if (fold_lower_limit_ >= fold_upper_limit_ ||
    unfolded_position_ < fold_lower_limit_ || unfolded_position_ > fold_upper_limit_ ||
    folded_position_ < fold_lower_limit_ || folded_position_ > fold_upper_limit_ ||
    fold_max_velocity_ <= 0 || fold_position_tolerance_ <= 0 || fold_velocity_tolerance_ <= 0 ||
    fold_feedback_timeout_ <= 0 || fold_motion_timeout_ <= 0 ||
    fold_hold_deviation_timeout_ <= 0 ||
    std::abs(folded_position_ - unfolded_position_) <= 2 * fold_position_tolerance_)
  {
    throw std::invalid_argument(controller_name + " positions, limits or timeouts are invalid");
  }
  PidParam parameters{5.0, 0.0, 0.0, 1.0, -1.0, -1.0, 1.0, 0.0};
  declare_pid_parameter(node_, controller_name + ".pid", parameters);
  get_pid_parameter(node_, controller_name + ".pid", parameters);
  for (const double value : {parameters.p, parameters.i, parameters.d, parameters.imax,
      parameters.imin, parameters.cmdmin, parameters.cmdmax, parameters.offset})
  {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(controller_name + " PID parameters must be finite");
    }
  }
  if (parameters.imin > parameters.imax || parameters.cmdmin > parameters.cmdmax) {
    throw std::invalid_argument(controller_name + " PID bounds are invalid");
  }
  fold_pid_.Init(
    parameters.p, parameters.i, parameters.d, parameters.imax, parameters.imin,
    parameters.cmdmax, parameters.cmdmin, parameters.offset);
  fold_state_.position = std::numeric_limits<double>::quiet_NaN();
  fold_state_.velocity = std::numeric_limits<double>::quiet_NaN();
  fold_state_sensor_->add_callback(
    [this](const rmoss_interfaces::msg::FoldState & data, const rclcpp::Time & stamp) {
      if (!std::isfinite(data.position) || !std::isfinite(data.velocity)) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (!fold_feedback_ready_) {
        // Booting in a folded or intermediate posture must not request an unfold.
        fold_target_position_ = data.position;
      }
      fold_state_.position = data.position;
      fold_state_.velocity = data.velocity;
      fold_state_.stamp = stamp;
      fold_feedback_stamp_ = std::chrono::steady_clock::now();
      fold_feedback_ready_ = true;
    });
  if (!posture_enabled_) {
    // Standalone fold control remains available for models without unified posture control.
    fold_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::FoldCmd>(
      "robot_base/fold_cmd", 10,
      std::bind(&GimbalController::fold_cb, this, std::placeholders::_1));
  }
  fold_state_pub_ = node_->create_publisher<rmoss_interfaces::msg::FoldState>(
    "robot_base/fold_state", rclcpp::QoS(1).transient_local());
  set_aiming_enabled(false);
}

bool GimbalController::fold_feedback_fresh() const
{
  return fold_feedback_ready_ && std::chrono::duration<double>(
    std::chrono::steady_clock::now() - fold_feedback_stamp_).count() <= fold_feedback_timeout_;
}

bool GimbalController::fold_at_position(double position) const
{
  return std::abs(fold_state_.position - position) <= fold_position_tolerance_ &&
         std::abs(fold_state_.velocity) <= fold_velocity_tolerance_;
}

void GimbalController::fold_fault(uint8_t error_code)
{
  fold_state_.state = fold_state_.FAULT;
  fold_state_.error_code = error_code;
  fold_moving_ = false;
  fold_deviation_pending_ = false;
  fold_pid_.Reset();
  fold_vel_actuator_->set(0.0);
}

void GimbalController::enable_fold(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!fold_vel_actuator_) {
    return;
  }
  fold_enabled_ = enable;
  if (!enable) {
    fold_fault(fold_state_.POWER_DISABLED);
    set_aiming_enabled(false);
  }
}

void GimbalController::fold_cb(const rmoss_interfaces::msg::FoldCmd::SharedPtr message)
{
  if (message->command != message->UNFOLD && message->command != message->FOLD) {
    RCLCPP_WARN(node_->get_logger(), "Unsupported fold command: %u", message->command);
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!fold_enabled_) {
    fold_fault(fold_state_.POWER_DISABLED);
    return;
  }
  if (!fold_feedback_fresh()) {
    fold_fault(fold_state_.FEEDBACK_TIMEOUT);
    return;
  }
  // A repeated request does not restart the motion timeout.
  if (fold_command_received_ && fold_command_ == message->command && fold_tid_ == message->tid) {
    return;
  }
  start_fold(message->command == message->FOLD, message->tid);
}

void GimbalController::start_fold(bool folded, uint8_t tid)
{
  fold_tid_ = tid;
  fold_state_.tid = tid;
  fold_command_ = folded ? rmoss_interfaces::msg::FoldCmd::FOLD :
    rmoss_interfaces::msg::FoldCmd::UNFOLD;
  fold_command_received_ = true;
  fold_target_position_ = folded ? folded_position_ : unfolded_position_;
  fold_state_.error_code = fold_state_.ERROR_NONE;
  fold_state_.state = folded ? fold_state_.FOLDING : fold_state_.UNFOLDING;
  fold_motion_started_ = std::chrono::steady_clock::now();
  fold_moving_ = true;
  fold_deviation_pending_ = false;
  fold_pid_.Reset();
  set_aiming_enabled(false);
}

void GimbalController::update_fold()
{
  if (!fold_vel_actuator_) {
    return;
  }
  if (fold_feedback_ready_ && !fold_feedback_fresh() && fold_state_.state != fold_state_.FAULT) {
    fold_fault(fold_state_.FEEDBACK_TIMEOUT);
  }
  if (!fold_enabled_ || !fold_feedback_fresh() || fold_state_.state == fold_state_.FAULT) {
    fold_vel_actuator_->set(0.0);
    set_aiming_enabled(false);
    return;
  }
  if (fold_command_received_ && fold_moving_) {
    const double motion_elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - fold_motion_started_).count();
    // Motion completion still requires both position and velocity to settle.
    if (fold_at_position(fold_target_position_)) {
      fold_state_.state = fold_command_ == rmoss_interfaces::msg::FoldCmd::FOLD ?
        fold_state_.FOLDED : fold_state_.UNFOLDED;
      fold_moving_ = false;
      fold_deviation_pending_ = false;
    } else if (motion_elapsed > fold_motion_timeout_) {
      fold_fault(fold_state_.MOTION_TIMEOUT);
    }
  } else if (fold_command_received_) {
    // Hold the target with PID; a velocity transient is not a new motion request.
    const bool position_valid =
      std::abs(fold_state_.position - fold_target_position_) <= fold_position_tolerance_;
    const double deviation_elapsed = fold_deviation_pending_ ?
      std::chrono::duration<double>(
      std::chrono::steady_clock::now() - fold_deviation_started_).count() : 0.0;
    if (position_valid) {
      fold_deviation_pending_ = false;
    } else if (!fold_deviation_pending_) {
      fold_deviation_started_ = std::chrono::steady_clock::now();
      fold_deviation_pending_ = true;
    } else if (deviation_elapsed >= fold_hold_deviation_timeout_) {
      fold_fault(fold_state_.POSTURE_DEVIATION);
    }
  } else {
    fold_state_.state = fold_at_position(unfolded_position_) ? fold_state_.UNFOLDED :
      (fold_at_position(folded_position_) ? fold_state_.FOLDED : fold_state_.UNKNOWN);
  }
  set_aiming_enabled(
    fold_state_.state == fold_state_.UNFOLDED &&
    (!posture_enabled_ || !posture_command_received_ ||
    posture_state_.state == posture_state_.NORMAL_READY));
  if (fold_state_.state == fold_state_.FAULT) {
    return;
  }
  double velocity = fold_pid_.Update(fold_state_.position - fold_target_position_, pid_period_);
  velocity = std::isfinite(velocity) ?
    std::clamp(velocity, -fold_max_velocity_, fold_max_velocity_) : 0.0;
  if ((fold_state_.position <= fold_lower_limit_ && velocity < 0) ||
    (fold_state_.position >= fold_upper_limit_ && velocity > 0))
  {
    velocity = 0.0;
  }
  fold_vel_actuator_->set(velocity);
}

void GimbalController::publish_fold_state()
{
  if (fold_state_pub_) {
    fold_state_pub_->publish(fold_state_);
  }
}

void GimbalController::initialize_posture(const std::string & controller_name)
{
  posture_center_timeout_ = node_->declare_parameter<double>(
    controller_name + ".center_timeout", 5.0);
  posture_transition_timeout_ = node_->declare_parameter<double>(
    controller_name + ".transition_timeout", 15.0);
  if (!std::isfinite(posture_center_timeout_) || posture_center_timeout_ <= 0.0 ||
    !std::isfinite(posture_transition_timeout_) ||
    posture_transition_timeout_ <= posture_center_timeout_)
  {
    throw std::invalid_argument("Posture timeouts must be positive and transition > center");
  }
  posture_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::PostureCmd>(
    "robot_base/posture_cmd", 10,
    std::bind(&GimbalController::posture_cb, this, std::placeholders::_1));
  posture_state_pub_ = node_->create_publisher<rmoss_interfaces::msg::PostureState>(
    "robot_base/posture_state", rclcpp::QoS(1).transient_local());
}

void GimbalController::set_spin_callback(std::function<void(bool)> callback)
{
  std::lock_guard<std::mutex> lock(mutex_);
  spin_callback_ = callback;
}

void GimbalController::dispatch_spin_command()
{
  std::function<void(bool)> callback;
  bool enabled = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!spin_command_pending_ || !spin_callback_) {
      return;
    }
    callback = spin_callback_;
    enabled = requested_spin_;
    spin_command_pending_ = false;
  }
  callback(enabled);
}

bool GimbalController::posture_feedback_ready()
{
  return fold_enabled_ && big_yaw_enabled_ && fold_feedback_fresh() &&
         big_yaw_feedback_fresh() && static_cast<bool>(spin_callback_);
}

void GimbalController::posture_fault(uint8_t error_code)
{
  posture_state_.state = posture_state_.FAULT;
  posture_state_.error_code = error_code;
  requested_spin_ = false;
  spin_command_pending_ = true;
  big_yaw_centering_ = true;
  big_yaw_pid_.Reset();
  set_aiming_enabled(false);
  uint8_t fold_error = fold_state_.POSTURE_FAULT;
  if (error_code == posture_state_.POWER_DISABLED) {
    fold_error = fold_state_.POWER_DISABLED;
  } else if (error_code == posture_state_.FOLD_TIMEOUT) {
    fold_error = fold_state_.MOTION_TIMEOUT;
  } else if (error_code == posture_state_.FEEDBACK_TIMEOUT) {
    fold_error = fold_state_.FEEDBACK_TIMEOUT;
  } else if (error_code == posture_state_.POSTURE_DEVIATION) {
    fold_error = fold_state_.POSTURE_DEVIATION;
  }
  const auto now = std::chrono::steady_clock::now();
  const double fold_age = fold_feedback_ready_ ?
    std::chrono::duration<double>(now - fold_feedback_stamp_).count() : -1.0;
  const double yaw_age = big_yaw_position_ready_ && big_yaw_velocity_ready_ ?
    std::max(
    std::chrono::duration<double>(now - big_yaw_position_stamp_).count(),
    std::chrono::duration<double>(now - big_yaw_velocity_stamp_).count()) : -1.0;
  RCLCPP_ERROR(
    node_->get_logger(),
    "Posture fault: tid=%u command=%u error=%u fold_position=%.6f target=%.6f "
    "fold_velocity=%.6f fold_feedback_age=%.3f big_yaw_feedback_age=%.3f",
    posture_state_.tid, posture_state_.command, error_code, fold_state_.position,
    fold_target_position_, fold_state_.velocity, fold_age, yaw_age);
  fold_fault(fold_error);
}

void GimbalController::posture_cb(
  const rmoss_interfaces::msg::PostureCmd::SharedPtr message)
{
  if (message->command != message->NORMAL && message->command != message->TUNNEL) {
    RCLCPP_WARN(node_->get_logger(), "Unsupported posture command: %u", message->command);
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (posture_command_received_ && posture_state_.tid == message->tid &&
      posture_state_.command == message->command)
    {
      return;
    }
    posture_command_received_ = true;
    posture_state_.tid = message->tid;
    posture_state_.command = message->command;
    posture_state_.error_code = posture_state_.ERROR_NONE;
    posture_started_ = std::chrono::steady_clock::now();
    requested_spin_ = false;
    spin_command_pending_ = true;
    big_yaw_centering_ = true;
    big_yaw_pid_.Reset();
    set_aiming_enabled(false);
    if (!spin_callback_) {
      posture_fault(posture_state_.NOT_CONFIGURED);
    } else if (!fold_enabled_ || !big_yaw_enabled_) {
      posture_fault(posture_state_.POWER_DISABLED);
    } else if (!posture_feedback_ready()) {
      posture_fault(posture_state_.FEEDBACK_TIMEOUT);
    } else if (message->command == message->TUNNEL) {
      // Hold the measured fold angle until big yaw has actually centered.
      fold_target_position_ = fold_state_.position;
      fold_command_received_ = false;
      fold_moving_ = false;
      fold_deviation_pending_ = false;
      fold_state_.state = fold_state_.UNKNOWN;
      fold_state_.error_code = fold_state_.ERROR_NONE;
      fold_pid_.Reset();
      posture_state_.state = posture_state_.CENTERING;
    } else {
      start_fold(false, message->tid);
      posture_state_.state = posture_state_.UNFOLDING;
    }
  }
  dispatch_spin_command();
}

void GimbalController::update_posture()
{
  if (!posture_enabled_ || !posture_command_received_) {
    return;
  }
  if (posture_state_.state == posture_state_.FAULT) {
    set_aiming_enabled(false);
    return;
  }
  if (!fold_enabled_ || !big_yaw_enabled_) {
    posture_fault(posture_state_.POWER_DISABLED);
    return;
  }
  if (!posture_feedback_ready()) {
    posture_fault(posture_state_.FEEDBACK_TIMEOUT);
    return;
  }
  if (fold_state_.state == fold_state_.FAULT) {
    if (fold_state_.error_code == fold_state_.MOTION_TIMEOUT) {
      posture_fault(posture_state_.FOLD_TIMEOUT);
    } else if (fold_state_.error_code == fold_state_.POSTURE_DEVIATION) {
      posture_fault(posture_state_.POSTURE_DEVIATION);
    } else if (fold_state_.error_code == fold_state_.POWER_DISABLED) {
      posture_fault(posture_state_.POWER_DISABLED);
    } else {
      posture_fault(posture_state_.FEEDBACK_TIMEOUT);
    }
    return;
  }
  const double elapsed = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - posture_started_).count();
  const bool ready = posture_state_.state == posture_state_.TUNNEL_READY ||
    posture_state_.state == posture_state_.NORMAL_READY;
  if (!ready && elapsed > posture_transition_timeout_) {
    posture_fault(posture_state_.TRANSITION_TIMEOUT);
    return;
  }
  if (posture_state_.state == posture_state_.CENTERING) {
    if (big_yaw_centered()) {
      start_fold(true, posture_state_.tid);
      posture_state_.state = posture_state_.FOLDING;
    } else if (elapsed > posture_center_timeout_) {
      posture_fault(posture_state_.CENTER_TIMEOUT);
    }
  } else if (posture_state_.state == posture_state_.FOLDING) {
    if (fold_state_.state == fold_state_.FOLDED &&
      fold_at_position(folded_position_) && big_yaw_centered())
    {
      posture_state_.state = posture_state_.TUNNEL_READY;
    }
  } else if (posture_state_.state == posture_state_.UNFOLDING) {
    if (fold_state_.state == fold_state_.UNFOLDED && fold_at_position(unfolded_position_)) {
      posture_state_.state = posture_state_.NORMAL_READY;
      big_yaw_centering_ = false;
      big_yaw_pid_.Reset();
      set_aiming_enabled(true);
      requested_spin_ = true;
      spin_command_pending_ = true;
    }
  }
}

void GimbalController::publish_posture_state()
{
  if (posture_state_pub_) {
    posture_state_.stamp = node_->now();
    posture_state_.feedback_ready = posture_feedback_ready();
    posture_state_pub_->publish(posture_state_);
  }
}

}  // namespace rmoss_gz_base
