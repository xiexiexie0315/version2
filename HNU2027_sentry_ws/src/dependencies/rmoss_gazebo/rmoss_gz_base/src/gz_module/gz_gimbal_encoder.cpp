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

#include "rmoss_gz_base/gz_gimbal_encoder.hpp"

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <cmath>


namespace rmoss_gz_base
{

IgnGimbalEncoder::IgnGimbalEncoder(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<ignition::transport::Node> gz_node,
  const std::string & gz_joint_state_topic)
: node_(node), gz_node_(gz_node)
{
  const std::string parameter_name = "gimbal_encoder.yaw_joint_names";
  if (!node_->has_parameter(parameter_name)) {
    node_->declare_parameter<std::vector<std::string>>(
      parameter_name, {"gimbal_yaw_odom_joint", "gimbal_yaw_joint"});
  }
  node_->get_parameter(parameter_name, yaw_joint_names_);
  if (yaw_joint_names_.empty() || std::any_of(
      yaw_joint_names_.begin(), yaw_joint_names_.end(),
      [](const std::string & name) {return name.empty();}))
  {
    throw std::invalid_argument(parameter_name + " must contain nonempty joint names");
  }
  position_sensor_ = std::make_shared<DataSensor<rmoss_interfaces::msg::Gimbal>>();
  velocity_sensor_ = std::make_shared<DataSensor<rmoss_interfaces::msg::Gimbal>>();
  gz_node_->Subscribe(gz_joint_state_topic, &IgnGimbalEncoder::gz_Joint_state_cb, this);
}

void IgnGimbalEncoder::gz_Joint_state_cb(const ignition::msgs::Model & msg)
{
  if (!enable_) {
    return;
  }
  rmoss_interfaces::msg::Gimbal position, velocity;
  std::vector<bool> found(yaw_joint_names_.size(), false);
  for (int i = 0; i < msg.joint_size(); i++) {
    if (msg.joint(i).name().find("gimbal_pitch_odom_joint") != std::string::npos) {
      position.pitch += msg.joint(i).axis1().position();
      velocity.pitch += msg.joint(i).axis1().velocity();
    }
    if (msg.joint(i).name().find("gimbal_pitch_joint") != std::string::npos) {
      position.pitch += msg.joint(i).axis1().position();
      velocity.pitch += msg.joint(i).axis1().velocity();
    }
    // Gazebo may qualify a joint name as model::joint; accept either spelling.
    const auto & full_name = msg.joint(i).name();
    const auto separator = full_name.rfind("::");
    const auto joint_name = separator == std::string::npos ?
      full_name : full_name.substr(separator + 2);
    for (size_t index = 0; index < yaw_joint_names_.size(); ++index) {
      if (yaw_joint_names_[index] != full_name && yaw_joint_names_[index] != joint_name) {
        continue;
      }
      // Missing or invalid encoder data must not fabricate a centered big yaw.
      if (found[index] || !msg.joint(i).has_axis1() ||
        !std::isfinite(msg.joint(i).axis1().position()) ||
        !std::isfinite(msg.joint(i).axis1().velocity()))
      {
        return;
      }
      position.yaw += msg.joint(i).axis1().position();
      velocity.yaw += msg.joint(i).axis1().velocity();
      found[index] = true;
      break;
    }
  }
  if (std::any_of(found.begin(), found.end(), [](bool value) {return !value;})) {
    return;
  }
  position_sensor_->update(position, node_->get_clock()->now());
  velocity_sensor_->update(velocity, node_->get_clock()->now());
}


}  // namespace rmoss_gz_base
