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

#include "pb2025_sentry_behavior/plugins/action/pub_speed_limit.hpp"

#include <cmath>

namespace pb2025_sentry_behavior
{

PublishSpeedLimitAction::PublishSpeedLimitAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: RosTopicPubStatefulActionNode(name, config, params)
{
}

BT::PortsList PublishSpeedLimitAction::providedPorts()
{
  return providedBasicPorts(
    {BT::InputPort<double>("speed_limit", 0.0, "Zero removes the external limit"),
     BT::InputPort<bool>("percentage", false, "Use a percentage of normal maximum velocity")});
}

bool PublishSpeedLimitAction::setMessage(nav2_msgs::msg::SpeedLimit & message)
{
  getInput("speed_limit", message.speed_limit);
  getInput("percentage", message.percentage);
  message.header.stamp = node_->now();
  return std::isfinite(message.speed_limit) && message.speed_limit >= 0 &&
         (!message.percentage || message.speed_limit <= 100);
}

// Limit lifetime is explicit in the XML, including cancellation while inside the tunnel.

}  // namespace pb2025_sentry_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(pb2025_sentry_behavior::PublishSpeedLimitAction, "PublishSpeedLimit");
