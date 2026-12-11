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

#include "pb2025_sentry_behavior/plugins/condition/is_hp_valid.hpp"

namespace pb2025_sentry_behavior
{
IsHpValidCondition::IsHpValidCondition(const std::string & name, const BT::NodeConfig & config)
: BT::SimpleConditionNode(name, std::bind(&IsHpValidCondition::checkHpValid, this), config)
{
}

BT::NodeStatus IsHpValidCondition::checkHpValid()
{
  auto msg = getInput<pb_rm_interfaces::msg::GameRobotHP>("key_port");
  if (!msg) {
    return BT::NodeStatus::FAILURE;
  }
  const auto mask = msg->hp_valid_mask & 0x0088;
  return mask == 0x0008 || mask == 0x0080 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

BT::PortsList IsHpValidCondition::providedPorts()
{
  return {BT::InputPort<pb_rm_interfaces::msg::GameRobotHP>(
    "key_port", "{@referee_allRobotHP}", "Own-sentry HP must have a valid mask bit")};
}
}  // namespace pb2025_sentry_behavior

#include "behaviortree_cpp/bt_factory.h"
BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<pb2025_sentry_behavior::IsHpValidCondition>("IsHpValid");
}
