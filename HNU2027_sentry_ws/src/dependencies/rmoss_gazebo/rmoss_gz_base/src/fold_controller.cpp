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

#include "rmoss_gz_base/fold_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace rmoss_gz_base
{

FoldController::FoldController(
  rclcpp::Node::SharedPtr node,
  Actuator<double>::SharedPtr fold_vel_actuator,
  Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_sensor,
  const std::function<void(bool)> & unfolded_callback,
  const std::string & controller_name)
: node_(node), fold_vel_actuator_(fold_vel_actuator), fold_state_sensor_(fold_state_sensor),
  unfolded_callback_(unfolded_callback)
{
  const auto parameter = [this, &controller_name](const std::string & name, double value) {
      return node_->declare_parameter<double>(controller_name + "." + name, value);
    };
  unfolded_position_ = parameter("unfolded_position", 0.0);
  folded_position_ = parameter("folded_position", 1.57079633);
  lower_limit_ = parameter("lower_limit", 0.0);
  upper_limit_ = parameter("upper_limit", 1.57079633);
  max_velocity_ = parameter("max_velocity", 1.0);
  position_tolerance_ = parameter("position_tolerance", 0.02);
  velocity_tolerance_ = parameter("velocity_tolerance", 0.05);
  feedback_timeout_ = parameter("feedback_timeout", 0.3);
  motion_timeout_ = parameter("motion_timeout", 8.0);
  for (const double value :
    {unfolded_position_, folded_position_, lower_limit_, upper_limit_, max_velocity_,
      position_tolerance_, velocity_tolerance_, feedback_timeout_, motion_timeout_})
  {
    if (!std::isfinite(value)) {
      throw std::invalid_argument(controller_name + " parameters must be finite");
    }
  }
  if (lower_limit_ >= upper_limit_ ||
    unfolded_position_ < lower_limit_ || unfolded_position_ > upper_limit_ ||
    folded_position_ < lower_limit_ || folded_position_ > upper_limit_ ||
    max_velocity_ <= 0 || position_tolerance_ <= 0 || velocity_tolerance_ <= 0 ||
    feedback_timeout_ <= 0 || motion_timeout_ <= 0 ||
    std::abs(folded_position_ - unfolded_position_) <= 2 * position_tolerance_)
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
  pid_.Init(
    parameters.p, parameters.i, parameters.d, parameters.imax, parameters.imin,
    parameters.cmdmax, parameters.cmdmin, parameters.offset);
  state_.position = std::numeric_limits<double>::quiet_NaN();
  state_.velocity = std::numeric_limits<double>::quiet_NaN();
  fold_state_sensor_->add_callback(
    [this](const rmoss_interfaces::msg::FoldState & data, const rclcpp::Time & stamp) {
      if (!std::isfinite(data.position) || !std::isfinite(data.velocity)) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      if (!feedback_ready_) {
        // Booting in a folded or intermediate posture must not request an unfold.
        target_position_ = data.position;
      }
      state_.position = data.position;
      state_.velocity = data.velocity;
      state_.stamp = stamp;
      feedback_stamp_ = std::chrono::steady_clock::now();
      feedback_ready_ = true;
    });
  fold_cmd_sub_ = node_->create_subscription<rmoss_interfaces::msg::FoldCmd>(
    "robot_base/fold_cmd", 10,
    std::bind(&FoldController::fold_cb, this, std::placeholders::_1));
  fold_state_pub_ = node_->create_publisher<rmoss_interfaces::msg::FoldState>(
    "robot_base/fold_state", rclcpp::QoS(1).transient_local());
  controller_timer_ =
    node_->create_wall_timer(pid_period_, std::bind(&FoldController::update, this));
  state_timer_ = node_->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&FoldController::publish_state, this));
}

bool FoldController::feedback_fresh() const
{
  return feedback_ready_ && std::chrono::duration<double>(
    std::chrono::steady_clock::now() - feedback_stamp_).count() <= feedback_timeout_;
}

bool FoldController::at_position(double position) const
{
  return std::abs(state_.position - position) <= position_tolerance_ &&
         std::abs(state_.velocity) <= velocity_tolerance_;
}

void FoldController::fault(uint8_t error_code)
{
  state_.state = state_.FAULT;
  state_.error_code = error_code;
  moving_ = false;
  pid_.Reset();
  fold_vel_actuator_->set(0.0);
}

void FoldController::enable(bool enable)
{
  std::lock_guard<std::mutex> lock(mutex_);
  enabled_ = enable;
  if (!enable) {
    fault(state_.POWER_DISABLED);
    if (unfolded_callback_) {
      unfolded_callback_(false);
    }
  }
}

void FoldController::fold_cb(const rmoss_interfaces::msg::FoldCmd::SharedPtr message)
{
  if (message->command != message->UNFOLD && message->command != message->FOLD) {
    RCLCPP_WARN(node_->get_logger(), "Unsupported fold command: %u", message->command);
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_) {
    fault(state_.POWER_DISABLED);
    return;
  }
  if (!feedback_fresh()) {
    fault(state_.FEEDBACK_TIMEOUT);
    return;
  }
  // A repeated request does not restart the motion timeout.
  if (command_received_ && command_ == message->command && tid_ == message->tid) {
    return;
  }
  tid_ = message->tid;
  state_.tid = tid_;
  command_ = message->command;
  command_received_ = true;
  target_position_ = command_ == message->FOLD ? folded_position_ : unfolded_position_;
  state_.error_code = state_.ERROR_NONE;
  state_.state = command_ == message->FOLD ? state_.FOLDING : state_.UNFOLDING;
  motion_started_ = std::chrono::steady_clock::now();
  moving_ = true;
  pid_.Reset();
  if (unfolded_callback_) {
    unfolded_callback_(false);
  }
}

void FoldController::update()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (feedback_ready_ && !feedback_fresh() && state_.state != state_.FAULT) {
    fault(state_.FEEDBACK_TIMEOUT);
  }
  if (!enabled_ || !feedback_fresh() || state_.state == state_.FAULT) {
    fold_vel_actuator_->set(0.0);
    if (unfolded_callback_) {
      unfolded_callback_(false);
    }
    return;
  }
  if (command_received_) {
    if (at_position(target_position_)) {
      state_.state = command_ == rmoss_interfaces::msg::FoldCmd::FOLD ?
        state_.FOLDED : state_.UNFOLDED;
      moving_ = false;
    } else {
      state_.state = command_ == rmoss_interfaces::msg::FoldCmd::FOLD ?
        state_.FOLDING : state_.UNFOLDING;
      if (!moving_) {
        motion_started_ = std::chrono::steady_clock::now();
        moving_ = true;
      }
      if (std::chrono::duration<double>(
          std::chrono::steady_clock::now() - motion_started_).count() > motion_timeout_)
      {
        fault(state_.MOTION_TIMEOUT);
      }
    }
  } else {
    state_.state = at_position(unfolded_position_) ? state_.UNFOLDED :
      (at_position(folded_position_) ? state_.FOLDED : state_.UNKNOWN);
  }
  if (unfolded_callback_) {
    unfolded_callback_(state_.state == state_.UNFOLDED);
  }
  if (state_.state == state_.FAULT) {
    return;
  }
  double velocity = pid_.Update(state_.position - target_position_, pid_period_);
  velocity = std::isfinite(velocity) ? std::clamp(velocity, -max_velocity_, max_velocity_) : 0.0;
  if ((state_.position <= lower_limit_ && velocity < 0) ||
    (state_.position >= upper_limit_ && velocity > 0))
  {
    velocity = 0.0;
  }
  fold_vel_actuator_->set(velocity);
}

void FoldController::publish_state()
{
  std::lock_guard<std::mutex> lock(mutex_);
  fold_state_pub_->publish(state_);
}

}  // namespace rmoss_gz_base
