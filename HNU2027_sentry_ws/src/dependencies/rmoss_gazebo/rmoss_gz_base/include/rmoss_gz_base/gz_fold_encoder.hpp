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

#ifndef RMOSS_GZ_BASE__GZ_FOLD_ENCODER_HPP_
#define RMOSS_GZ_BASE__GZ_FOLD_ENCODER_HPP_

#include <atomic>
#include <memory>
#include <string>

#include "ignition/transport/Node.hh"
#include "hardware_interface.hpp"
#include "rmoss_interfaces/msg/fold_state.hpp"

namespace rmoss_gz_base
{

class IgnFoldEncoder
{
public:
  IgnFoldEncoder(
    rclcpp::Node::SharedPtr node,
    std::shared_ptr<ignition::transport::Node> gz_node,
    const std::string & gz_joint_state_topic);

  void enable(bool enable) {enable_ = enable;}
  Sensor<rmoss_interfaces::msg::FoldState>::SharedPtr get_state_sensor() {return state_sensor_;}

private:
  void gz_joint_state_cb(const ignition::msgs::Model & message);

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<ignition::transport::Node> gz_node_;
  std::atomic<bool> enable_{false};
  std::string joint_name_;
  std::shared_ptr<DataSensor<rmoss_interfaces::msg::FoldState>> state_sensor_;
};

}  // namespace rmoss_gz_base

#endif  // RMOSS_GZ_BASE__GZ_FOLD_ENCODER_HPP_
