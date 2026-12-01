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

#ifndef RMOSS_GZ_BASE__FOLD_CONTROLLER_HPP_
#define RMOSS_GZ_BASE__FOLD_CONTROLLER_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "hardware_interface.hpp"
#include "pid.hpp"
#include "rmoss_interfaces/msg/fold_cmd.hpp"
#include "rmoss_interfaces/msg/fold_state.hpp"

namespace rmoss_gz_base
{

class FoldController
{
public:
  FoldController(
    rclcpp::Node::SharedPtr node,
    Actuator<double>::SharedPtr fold_vel_actuator,
    Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_sensor,
    const std::function<void(bool)> & unfolded_callback = {},
    const std::string & controller_name = "fold_controller");

  void enable(bool enable);

private:
  void fold_cb(const rmoss_interfaces::msg::FoldCmd::SharedPtr message);
  void update();
  void publish_state();
  void fault(uint8_t error_code);
  bool feedback_fresh() const;
  bool at_position(double position) const;

  rclcpp::Node::SharedPtr node_;
  Actuator<double>::SharedPtr fold_vel_actuator_;
  Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_sensor_;
  std::function<void(bool)> unfolded_callback_;
  rclcpp::Subscription<rmoss_interfaces::msg::FoldCmd>::SharedPtr fold_cmd_sub_;
  rclcpp::Publisher<rmoss_interfaces::msg::FoldState>::SharedPtr fold_state_pub_;
  rclcpp::TimerBase::SharedPtr controller_timer_;
  rclcpp::TimerBase::SharedPtr state_timer_;

  ignition::math::PID pid_;
  std::chrono::nanoseconds pid_period_{std::chrono::milliseconds(10)};
  rmoss_interfaces::msg::FoldState state_;
  double unfolded_position_;
  double folded_position_;
  double lower_limit_;
  double upper_limit_;
  double max_velocity_;
  double position_tolerance_;
  double velocity_tolerance_;
  double feedback_timeout_;
  double motion_timeout_;
  double target_position_{0};
  bool enabled_{true};
  bool feedback_ready_{false};
  bool command_received_{false};
  bool moving_{false};
  uint8_t tid_{0};
  uint8_t command_{rmoss_interfaces::msg::FoldCmd::UNFOLD};
  std::chrono::steady_clock::time_point feedback_stamp_;
  std::chrono::steady_clock::time_point motion_started_;
  mutable std::mutex mutex_;
};

}  // namespace rmoss_gz_base

#endif  // RMOSS_GZ_BASE__FOLD_CONTROLLER_HPP_
