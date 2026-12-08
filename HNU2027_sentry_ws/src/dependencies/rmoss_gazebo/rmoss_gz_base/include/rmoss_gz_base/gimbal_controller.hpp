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

#ifndef RMOSS_GZ_BASE__GIMBAL_CONTROLLER_HPP_
#define RMOSS_GZ_BASE__GIMBAL_CONTROLLER_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rmoss_interfaces/msg/gimbal_cmd.hpp"
#include "rmoss_interfaces/msg/fold_cmd.hpp"
#include "rmoss_interfaces/msg/fold_state.hpp"
#include "rmoss_interfaces/msg/posture_cmd.hpp"
#include "rmoss_interfaces/msg/posture_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "rmoss_interfaces/msg/gimbal.hpp"
#include "pid.hpp"
#include "hardware_interface.hpp"

namespace rmoss_gz_base
{

class GimbalController
{
public:
  GimbalController(
    rclcpp::Node::SharedPtr node,
    Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator,
    Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor,
    const std::string & controller_name = "gimbal_controller",
    Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_actuator = nullptr,
    Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_position_sensor = nullptr,
    Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_velocity_sensor = nullptr,
    Actuator<double>::SharedPtr fold_vel_actuator = nullptr,
    Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_sensor = nullptr);
  ~GimbalController() {}

public:
  void set_yaw_pid(struct PidParam pid_param);
  void set_pitch_pid(struct PidParam pid_param);
  // set gimbal's motor limit (TODO)
  // void set_yaw_motor_limit(double min, double max) {}
  // void set_pitch_motor_limit(double min, double max) {}
  void reset();
  // This enable controls small yaw and pitch; folding must not stop big yaw control.
  void enable(bool enable);
  void enable_big_yaw(bool enable);
  void enable_fold(bool enable);
  void set_chassis_yaw_rate(double velocity);
  void set_big_yaw_centering(bool enable);
  bool is_big_yaw_centered();
  void set_spin_callback(std::function<void(bool)> callback);

private:
  void gimbal_cb(const rmoss_interfaces::msg::GimbalCmd::SharedPtr msg);
  void gimbal_joint_cb(const sensor_msgs::msg::JointState::SharedPtr msg);
  void update();
  void update_aiming();
  void gimbal_state_timer_cb();
  void update_big_yaw();
  bool big_yaw_feedback_fresh();
  void initialize_fold(const std::string & controller_name);
  void fold_cb(const rmoss_interfaces::msg::FoldCmd::SharedPtr message);
  void update_fold();
  void publish_fold_state();
  void fold_fault(uint8_t error_code);
  bool fold_feedback_fresh() const;
  bool fold_at_position(double position) const;
  void set_aiming_enabled(bool enable);
  void start_fold(bool folded, uint8_t tid);
  void initialize_posture(const std::string & controller_name);
  void posture_cb(const rmoss_interfaces::msg::PostureCmd::SharedPtr message);
  void update_posture();
  void publish_posture_state();
  void posture_fault(uint8_t error_code);
  bool posture_feedback_ready();
  bool big_yaw_centered();
  void dispatch_spin_command();

private:
  rclcpp::Node::SharedPtr node_;
  // ros pub and sub
  rclcpp::Subscription<rmoss_interfaces::msg::GimbalCmd>::SharedPtr rmoss_gimbal_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr ros_gimbal_cmd_sub_;
  rclcpp::Publisher<rmoss_interfaces::msg::Gimbal>::SharedPtr rmoss_gimbal_state_pub_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
  rclcpp::TimerBase::SharedPtr gimbal_state_timer_;
  // control interface
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_vel_actuator_;
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr gimbal_pos_sensor_;
  Actuator<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_actuator_;
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_position_sensor_;
  Sensor<rmoss_interfaces::msg::Gimbal>::SharedPtr big_yaw_velocity_sensor_;
  double chassis_yaw_rate_{0};
  double big_yaw_position_{0};
  double big_yaw_velocity_{0};
  double big_yaw_max_velocity_{0};
  bool big_yaw_scan_enabled_{false};
  double big_yaw_scan_speed_{0};
  double big_yaw_position_tolerance_{0};
  double big_yaw_velocity_tolerance_{0};
  double big_yaw_feedback_timeout_{0};
  double big_yaw_command_timeout_{0};
  bool big_yaw_enabled_{true};
  bool big_yaw_centering_{false};
  bool big_yaw_position_ready_{false};
  bool big_yaw_velocity_ready_{false};
  bool chassis_yaw_rate_ready_{false};
  std::chrono::steady_clock::time_point big_yaw_position_stamp_;
  std::chrono::steady_clock::time_point big_yaw_velocity_stamp_;
  std::chrono::steady_clock::time_point chassis_yaw_rate_stamp_;
  PidParam big_yaw_pid_param_;
  ignition::math::PID big_yaw_pid_;
  // Fold control shares the gimbal timer and mutex.
  Actuator<double>::SharedPtr fold_vel_actuator_;
  Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_sensor_;
  rclcpp::Subscription<rmoss_interfaces::msg::FoldCmd>::SharedPtr fold_cmd_sub_;
  rclcpp::Publisher<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_pub_;
  ignition::math::PID fold_pid_;
  rmoss_interfaces::msg::FoldState fold_state_;
  double unfolded_position_{0};
  double folded_position_{0};
  double fold_lower_limit_{0};
  double fold_upper_limit_{0};
  double fold_max_velocity_{0};
  double fold_position_tolerance_{0};
  double fold_velocity_tolerance_{0};
  double fold_feedback_timeout_{0};
  double fold_motion_timeout_{0};
  double fold_hold_deviation_timeout_{0};
  double fold_target_position_{0};
  bool fold_enabled_{true};
  bool fold_feedback_ready_{false};
  bool fold_command_received_{false};
  bool fold_moving_{false};
  bool fold_deviation_pending_{false};
  uint8_t fold_tid_{0};
  uint8_t fold_command_{rmoss_interfaces::msg::FoldCmd::UNFOLD};
  std::chrono::steady_clock::time_point fold_feedback_stamp_;
  std::chrono::steady_clock::time_point fold_motion_started_;
  std::chrono::steady_clock::time_point fold_deviation_started_;
  // Unified posture sequencing stays inside the gimbal controller.
  bool posture_enabled_{false};
  bool posture_command_received_{false};
  uint8_t posture_command_{rmoss_interfaces::msg::PostureCmd::NORMAL};
  bool spin_command_pending_{false};
  bool requested_spin_{false};
  double posture_center_timeout_{0};
  double posture_transition_timeout_{0};
  rmoss_interfaces::msg::PostureState posture_state_;
  std::chrono::steady_clock::time_point posture_started_;
  std::function<void(bool)> spin_callback_;
  rclcpp::Subscription<rmoss_interfaces::msg::PostureCmd>::SharedPtr posture_cmd_sub_;
  rclcpp::Publisher<rmoss_interfaces::msg::PostureState>::SharedPtr posture_state_pub_;
  // target data
  double target_pitch_{0};
  double target_yaw_{0};
  double cur_pitch_{0};
  double cur_yaw_{0};
  // pid and pid parameter
  PidParam picth_pid_param_;
  PidParam yaw_pid_param_;
  ignition::math::PID picth_pid_;
  ignition::math::PID yaw_pid_;
  std::chrono::nanoseconds pid_period_;
  // flag
  bool enabled_{true};
  bool feedback_ready_{false};
  bool yaw_target_received_{false};
  bool pitch_target_received_{false};
  double max_yaw_velocity_{0};
  double max_pitch_velocity_{0};
  double feedback_timeout_{0};
  std::chrono::steady_clock::time_point feedback_stamp_;
  std::mutex mutex_;
};

}  // namespace rmoss_gz_base

#endif  // RMOSS_GZ_BASE__GIMBAL_CONTROLLER_HPP_
