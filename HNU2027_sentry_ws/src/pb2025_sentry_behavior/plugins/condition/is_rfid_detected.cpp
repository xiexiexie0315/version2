// Copyright 2025 Lihan Chen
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

#include "pb2025_sentry_behavior/plugins/condition/is_rfid_detected.hpp"

namespace pb2025_sentry_behavior
{

IsRfidDetectedCondition::IsRfidDetectedCondition(
  const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsRfidDetectedCondition::checkRfidStatus, this), config)
{
}

BT::NodeStatus IsRfidDetectedCondition::checkRfidStatus()
{
  auto msg = getInput<pb_rm_interfaces::msg::RfidStatus>("key_port");
  if (!msg) {
    RCLCPP_ERROR(logger_, "RfidStatus message is not available");
    return BT::NodeStatus::FAILURE;
  }
  bool supply_zone, r_highland_control_zone, b_highland_control_zone, central_control_zone;
  getInput("supply_zone", supply_zone);
  getInput("r_highland_control_zone", r_highland_control_zone);
  getInput("b_highland_control_zone", b_highland_control_zone);
  getInput("central_control_zone", central_control_zone);
  const bool detected = (supply_zone && (msg->status & (1u << 0))) ||
                        (r_highland_control_zone && (msg->status & (1u << 11))) ||
                        (b_highland_control_zone && (msg->status & (1u << 12))) ||
                        (central_control_zone && (msg->status & (1u << 13)));
  return detected ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::PortsList IsRfidDetectedCondition::providedPorts()
{
  return {
    BT::InputPort<pb_rm_interfaces::msg::RfidStatus>(
      "key_port", "{@referee_rfidStatus}", "Raw RFID bitmaps on blackboard"),
    BT::InputPort<bool>("supply_zone", false, "己方补给区，status bit 0"),
    BT::InputPort<bool>("r_highland_control_zone", false, "R 高地控制区，status bit 11"),
    BT::InputPort<bool>("b_highland_control_zone", false, "B 高地控制区，status bit 12"),
    BT::InputPort<bool>("central_control_zone", false, "中央控制区，status bit 13")};
}
}  // namespace pb2025_sentry_behavior

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb2025_sentry_behavior::IsRfidDetectedCondition>("IsRfidDetected");
}
