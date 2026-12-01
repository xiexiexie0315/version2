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

#include "pb2025_sentry_behavior/plugins/action/set_fold_state.hpp"

#include <cmath>

namespace pb2025_sentry_behavior
{

SetFoldStateAction::SetFoldStateAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, config), node_(params.nh), feedback_(std::make_shared<Feedback>())
{
  const auto cache = feedback_;
  subscription_ = node_->create_subscription<rmoss_interfaces::msg::FoldState>(
    node_->get_parameter("tunnel_navigation.fold_state_topic").as_string(),
    rclcpp::QoS(1).transient_local(), [cache](rmoss_interfaces::msg::FoldState::SharedPtr message) {
      std::lock_guard<std::mutex> lock(cache->mutex);
      cache->message = message;
      cache->received = std::chrono::steady_clock::now();
    });
  publisher_ = node_->create_publisher<rmoss_interfaces::msg::FoldCmd>(
    node_->get_parameter("tunnel_navigation.fold_cmd_topic").as_string(), 10);
  stop_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
    node_->get_parameter("tunnel_navigation.stop_topic").as_string(), 10);
  spin_pub_ = node_->create_publisher<example_interfaces::msg::Float32>(
    node_->get_parameter("tunnel_navigation.spin_topic").as_string(), 10);
}

BT::PortsList SetFoldStateAction::providedPorts()
{
  return {
    BT::InputPort<bool>("folded", false, "Requested posture"),
    BT::InputPort<double>("timeout", 10.0, "Command and feedback timeout in seconds")};
}

void SetFoldStateAction::stop()
{
  spin_pub_->publish(example_interfaces::msg::Float32());
  stop_pub_->publish(geometry_msgs::msg::Twist());
}

BT::NodeStatus SetFoldStateAction::onStart()
{
  getInput("folded", folded_);
  getInput("timeout", timeout_);
  if (!std::isfinite(timeout_) || timeout_ <= 0) {
    return BT::NodeStatus::FAILURE;
  }
  sent_ = false;
  started_ = std::chrono::steady_clock::now();
  stop();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SetFoldStateAction::onRunning()
{
  stop();
  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double>(now - started_).count() > timeout_) {
    RCLCPP_ERROR(node_->get_logger(), "Fold posture request timed out");
    return BT::NodeStatus::FAILURE;
  }
  std::lock_guard<std::mutex> lock(feedback_->mutex);
  const auto message = feedback_->message;
  if (
    !message || std::chrono::duration<double>(now - feedback_->received).count() > 0.5 ||
    !std::isfinite(message->position) || !std::isfinite(message->velocity)) {
    return BT::NodeStatus::RUNNING;
  }
  const auto age =
    (node_->now() - rclcpp::Time(message->stamp, node_->get_clock()->get_clock_type())).seconds();
  if (age < 0 || age > 0.5) {
    return BT::NodeStatus::RUNNING;
  }
  if (!sent_) {
    if (publisher_->get_subscription_count() == 0) {
      return BT::NodeStatus::RUNNING;
    }
    rmoss_interfaces::msg::FoldCmd command;
    tid_ = static_cast<uint8_t>(message->tid + 1);
    command.tid = tid_;
    command.command = folded_ ? command.FOLD : command.UNFOLD;
    sent_at_ = now;
    publisher_->publish(command);
    sent_ = true;
    return BT::NodeStatus::RUNNING;
  }
  // Ignore latched feedback from before this request, including wrapped task ids.
  if (message->tid != tid_ || feedback_->received <= sent_at_) {
    return BT::NodeStatus::RUNNING;
  }
  if (message->state == message->FAULT) {
    RCLCPP_ERROR(node_->get_logger(), "Fold controller fault: %u", message->error_code);
    return BT::NodeStatus::FAILURE;
  }
  const auto expected = folded_ ? message->FOLDED : message->UNFOLDED;
  return message->state == expected ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
}

void SetFoldStateAction::onHalted()
{
  // The mechanism retains its requested posture; never send an automatic unfold.
  stop();
}

}  // namespace pb2025_sentry_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(pb2025_sentry_behavior::SetFoldStateAction, "SetFoldState");
