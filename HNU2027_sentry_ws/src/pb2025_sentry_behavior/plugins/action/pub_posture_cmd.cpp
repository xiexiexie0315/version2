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

#include "pb2025_sentry_behavior/plugins/action/pub_posture_cmd.hpp"

namespace pb2025_sentry_behavior
{

PublishPostureCmdAction::PublishPostureCmdAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: Base(name, config, params)
{
  configureTopics(
    node_->get_parameter("tunnel_navigation.posture_cmd_topic").as_string(),
    {node_->get_parameter("tunnel_navigation.posture_state_topic").as_string()});
  stop_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
    node_->get_parameter("tunnel_navigation.stop_topic").as_string(), 10);
}

BT::PortsList PublishPostureCmdAction::providedPorts()
{
  return providedBasicPorts(
    {BT::InputPort<std::string>("posture", "NORMAL", "Requested NORMAL or TUNNEL posture")});
}

bool PublishPostureCmdAction::onRequestStart()
{
  std::string posture;
  if (!getInput("posture", posture)) {
    return false;
  }
  if (posture == "TUNNEL") {
    command_ = rmoss_interfaces::msg::PostureCmd::TUNNEL;
  } else if (posture == "NORMAL") {
    command_ = rmoss_interfaces::msg::PostureCmd::NORMAL;
  } else {
    RCLCPP_ERROR(node_->get_logger(), "Unsupported posture: %s", posture.c_str());
    return false;
  }
  return true;
}

bool PublishPostureCmdAction::sampleFresh(const FeedbackSample & sample)
{
  if (!feedbackFresh(sample, 0.5)) {
    return false;
  }
  const double age =
    (node_->now() - rclcpp::Time(sample.message->stamp, node_->get_clock()->get_clock_type()))
      .seconds();
  return age >= 0.0 && age <= 0.5;
}

BT::NodeStatus PublishPostureCmdAction::readyToPublish()
{
  const auto sample = latestFeedback(0);
  return sampleFresh(sample) && sample.message->feedback_ready ? BT::NodeStatus::SUCCESS
                                                               : BT::NodeStatus::RUNNING;
}

bool PublishPostureCmdAction::setMessage(rmoss_interfaces::msg::PostureCmd & message)
{
  const auto sample = latestFeedback(0);
  if (!sample.message) {
    return false;
  }
  tid_ = static_cast<uint8_t>(sample.message->tid + 1);
  message.tid = tid_;
  message.command = command_;
  return true;
}

BT::NodeStatus PublishPostureCmdAction::onFeedback()
{
  const auto sample = latestFeedback(0);
  if (
    !sampleFresh(sample) || sample.received <= sentAt() || sample.message->tid != tid_ ||
    sample.message->command != command_) {
    return BT::NodeStatus::RUNNING;
  }
  if (sample.message->state == sample.message->FAULT) {
    RCLCPP_ERROR(node_->get_logger(), "Posture controller fault: %u", sample.message->error_code);
    return BT::NodeStatus::FAILURE;
  }
  const auto expected = command_ == rmoss_interfaces::msg::PostureCmd::TUNNEL
                          ? sample.message->TUNNEL_READY
                          : sample.message->NORMAL_READY;
  return sample.message->feedback_ready && sample.message->state == expected
           ? BT::NodeStatus::SUCCESS
           : BT::NodeStatus::RUNNING;
}

void PublishPostureCmdAction::onWaiting()
{
  // Translation remains an upper-level responsibility during mechanism motion.
  stop_pub_->publish(geometry_msgs::msg::Twist());
}

void PublishPostureCmdAction::onInterrupted()
{
  // Cancellation never requests an unfold or changes the lower controller's posture.
  onWaiting();
}

}  // namespace pb2025_sentry_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(pb2025_sentry_behavior::PublishPostureCmdAction, "PublishPostureCmd");
