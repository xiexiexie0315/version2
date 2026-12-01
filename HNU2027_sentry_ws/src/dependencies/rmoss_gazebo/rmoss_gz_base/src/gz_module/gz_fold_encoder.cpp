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

#include "rmoss_gz_base/gz_fold_encoder.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace rmoss_gz_base
{

IgnFoldEncoder::IgnFoldEncoder(
  rclcpp::Node::SharedPtr node,
  std::shared_ptr<ignition::transport::Node> gz_node,
  const std::string & gz_joint_state_topic)
: node_(node), gz_node_(gz_node)
{
  joint_name_ = node_->declare_parameter<std::string>("fold_encoder.joint_name", "fold_roll");
  if (joint_name_.empty()) {
    throw std::invalid_argument("fold_encoder.joint_name must not be empty");
  }
  state_sensor_ = std::make_shared<DataSensor<rmoss_interfaces::msg::FoldState>>();
  gz_node_->Subscribe(gz_joint_state_topic, &IgnFoldEncoder::gz_joint_state_cb, this);
}

void IgnFoldEncoder::gz_joint_state_cb(const ignition::msgs::Model & message)
{
  if (!enable_) {
    return;
  }
  for (const auto & joint : message.joint()) {
    const auto & full_name = joint.name();
    const auto separator = full_name.rfind("::");
    const auto name = separator == std::string::npos ? full_name : full_name.substr(separator + 2);
    if (full_name != joint_name_ && name != joint_name_) {
      continue;
    }
    // A missing joint or axis must never become a fabricated zero-angle measurement.
    if (!joint.has_axis1()) {
      return;
    }
    const auto & axis = joint.axis1();
    if (!std::isfinite(axis.position()) || !std::isfinite(axis.velocity())) {
      return;
    }
    rmoss_interfaces::msg::FoldState feedback;
    const auto stamp = node_->get_clock()->now();
    feedback.stamp = stamp;
    feedback.position = axis.position();
    feedback.velocity = axis.velocity();
    state_sensor_->update(feedback, stamp);
    return;
  }
}

}  // namespace rmoss_gz_base
