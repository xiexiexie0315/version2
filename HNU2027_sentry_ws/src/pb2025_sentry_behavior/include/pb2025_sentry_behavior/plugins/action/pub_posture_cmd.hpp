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

#ifndef PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__PUB_POSTURE_CMD_HPP_
#define PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__PUB_POSTURE_CMD_HPP_

#include <string>

#include "behaviortree_ros2/bt_topic_pub_feedback_action_node.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rmoss_interfaces/msg/posture_cmd.hpp"
#include "rmoss_interfaces/msg/posture_state.hpp"

namespace pb2025_sentry_behavior
{

class PublishPostureCmdAction
: public BT::RosTopicPubFeedbackActionNode<
    rmoss_interfaces::msg::PostureCmd, rmoss_interfaces::msg::PostureState>
{
public:
  using Base = BT::RosTopicPubFeedbackActionNode<
    rmoss_interfaces::msg::PostureCmd, rmoss_interfaces::msg::PostureState>;
  PublishPostureCmdAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);
  static BT::PortsList providedPorts();

protected:
  bool onRequestStart() override;
  BT::NodeStatus readyToPublish() override;
  bool setMessage(rmoss_interfaces::msg::PostureCmd & message) override;
  BT::NodeStatus onFeedback() override;
  void onWaiting() override;
  void onInterrupted() override;

private:
  bool sampleFresh(const FeedbackSample & sample);
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_pub_;
  uint8_t command_{rmoss_interfaces::msg::PostureCmd::NORMAL};
  uint8_t tid_{0};
};

}  // namespace pb2025_sentry_behavior
#endif  // PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__PUB_POSTURE_CMD_HPP_
