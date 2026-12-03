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

#include "pb2025_sentry_behavior/plugins/action/pub_tunnel_gate.hpp"

#include <iomanip>
#include <random>
#include <sstream>

namespace pb2025_sentry_behavior
{

PublishTunnelGateAction::PublishTunnelGateAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: Base(name, config, params)
{
  configureTopics(
    node_->get_parameter("tunnel_navigation.gate_cmd_topic").as_string(),
    {node_->get_parameter("tunnel_navigation.global_costmap_gate").as_string() + "/state",
     node_->get_parameter("tunnel_navigation.local_costmap_gate").as_string() + "/state"},
    2);
}

BT::PortsList PublishTunnelGateAction::providedPorts()
{
  return providedBasicPorts(
    {BT::InputPort<std::string>("tunnel_id", "Tunnel identifier"),
     BT::InputPort<bool>("open", false, "Requested gate state")},
    5.0);
}

std::string PublishTunnelGateAction::newRequestId()
{
  std::random_device random;
  std::ostringstream id;
  id << std::hex << std::setfill('0');
  for (int i = 0; i < 4; ++i) {
    id << std::setw(8) << random();
  }
  return id.str();
}

bool PublishTunnelGateAction::onRequestStart()
{
  if (!getInput("tunnel_id", tunnel_id_) || tunnel_id_.empty()) {
    return false;
  }
  getInput("open", open_);
  rollback_ = false;
  setMinimumSubscribers(2);
  return true;
}

bool PublishTunnelGateAction::setMessage(pb_rm_interfaces::msg::TunnelGateCmd & message)
{
  request_id_ = newRequestId();
  message.request_id = request_id_;
  message.tunnel_id = tunnel_id_;
  message.open = open_ && !rollback_;
  return true;
}

BT::NodeStatus PublishTunnelGateAction::closeAfterFailure()
{
  if (open_ && requestSent() && !rollback_) {
    rollback_ = true;
    // Attempt closure even if one costmap has disconnected.
    setMinimumSubscribers(0);
    restartRequest();
    return BT::NodeStatus::RUNNING;
  }
  return BT::NodeStatus::FAILURE;
}

BT::NodeStatus PublishTunnelGateAction::onFeedback()
{
  const bool expected_open = open_ && !rollback_;
  for (std::size_t i = 0; i < 2; ++i) {
    const auto sample = latestFeedback(i, [this](const auto & state) {
      return state.tunnel_id == tunnel_id_ && state.request_id == request_id_;
    });
    if (!feedbackFresh(sample, 1.0) || sample.received <= sentAt()) {
      return BT::NodeStatus::RUNNING;
    }
    const auto & state = *sample.message;
    if (!state.accepted) {
      RCLCPP_ERROR(node_->get_logger(), "Gate rejected: %s", state.reason.c_str());
      return closeAfterFailure();
    }
    if (
      !state.applied || !state.transform_valid || state.open != expected_open ||
      state.requested_open != expected_open || state.applied_request_id != request_id_ ||
      state.requested_revision != state.applied_revision) {
      return BT::NodeStatus::RUNNING;
    }
  }
  return rollback_ ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

BT::NodeStatus PublishTunnelGateAction::onTimeout()
{
  const auto recovery = closeAfterFailure();
  if (recovery == BT::NodeStatus::RUNNING) {
    return recovery;
  }
  return Base::onTimeout();
}

void PublishTunnelGateAction::onInterrupted()
{
  if (open_ && requestSent()) {
    pb_rm_interfaces::msg::TunnelGateCmd message;
    message.request_id = newRequestId();
    message.tunnel_id = tunnel_id_;
    message.open = false;
    publishMessage(message);
  }
}

}  // namespace pb2025_sentry_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(pb2025_sentry_behavior::PublishTunnelGateAction, "PublishTunnelGate");
