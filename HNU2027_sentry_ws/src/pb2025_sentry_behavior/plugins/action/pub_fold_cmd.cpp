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

#include "pb2025_sentry_behavior/plugins/action/pub_fold_cmd.hpp"

#include <cmath>

namespace pb2025_sentry_behavior
{

PublishFoldCmdAction::PublishFoldCmdAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: Base(name, config, params)
{
  configureTopics(
    node_->get_parameter("tunnel_navigation.fold_cmd_topic").as_string(),
    {node_->get_parameter("tunnel_navigation.fold_state_topic").as_string()});
  stop_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
    node_->get_parameter("tunnel_navigation.stop_topic").as_string(), 10);
  spin_pub_ = node_->create_publisher<example_interfaces::msg::Float32>(
    node_->get_parameter("tunnel_navigation.spin_topic").as_string(), 10);
}

BT::PortsList PublishFoldCmdAction::providedPorts()
{
  return providedBasicPorts({BT::InputPort<bool>("folded", false, "Requested posture")});
}

bool PublishFoldCmdAction::onRequestStart()
{
  return static_cast<bool>(getInput("folded", folded_));
}

BT::NodeStatus PublishFoldCmdAction::readyToPublish()
{
  const auto sample = latestFeedback(0);
  if (
    !feedbackFresh(sample, 0.5) || !std::isfinite(sample.message->position) ||
    !std::isfinite(sample.message->velocity)) {
    return BT::NodeStatus::RUNNING;
  }
  const double age =
    (node_->now() - rclcpp::Time(sample.message->stamp, node_->get_clock()->get_clock_type()))
      .seconds();
  return age >= 0 && age <= 0.5 ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

bool PublishFoldCmdAction::setMessage(rmoss_interfaces::msg::FoldCmd & message)
{
  const auto sample = latestFeedback(0);
  if (!sample.message) {
    return false;
  }
  tid_ = static_cast<uint8_t>(sample.message->tid + 1);
  message.tid = tid_;
  message.command = folded_ ? message.FOLD : message.UNFOLD;
  return true;
}

BT::NodeStatus PublishFoldCmdAction::onFeedback()
{
  const auto sample = latestFeedback(0);
  if (
    readyToPublish() != BT::NodeStatus::SUCCESS || sample.received <= sentAt() ||
    sample.message->tid != tid_) {
    return BT::NodeStatus::RUNNING;
  }
  if (sample.message->state == sample.message->FAULT) {
    RCLCPP_ERROR(node_->get_logger(), "Fold controller fault: %u", sample.message->error_code);
    return BT::NodeStatus::FAILURE;
  }
  const auto expected = folded_ ? sample.message->FOLDED : sample.message->UNFOLDED;
  return sample.message->state == expected ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

void PublishFoldCmdAction::onWaiting()
{
  spin_pub_->publish(example_interfaces::msg::Float32());
  stop_pub_->publish(geometry_msgs::msg::Twist());
}

void PublishFoldCmdAction::onInterrupted()
{
  // Cancellation does not change the requested mechanism posture.
  onWaiting();
}

}  // namespace pb2025_sentry_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(pb2025_sentry_behavior::PublishFoldCmdAction, "PublishFoldCmd");
