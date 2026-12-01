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

#include "pb2025_sentry_behavior/plugins/action/set_tunnel_gate.hpp"

#include <cmath>

namespace pb2025_sentry_behavior
{

SetTunnelGateAction::SetTunnelGateAction(
  const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
: BT::StatefulActionNode(name, config), node_(params.nh)
{
  for (size_t i = 0; i < clients_.size(); ++i) {
    const auto prefix = i == 0 ? "global_costmap" : "local_costmap";
    const auto base =
      node_->get_parameter(std::string("tunnel_navigation.") + prefix + "_gate").as_string();
    clients_[i] = node_->create_client<Service>(base + "/set_state");
    feedback_[i] = std::make_shared<Feedback>();
    const auto cache = feedback_[i];
    subscriptions_[i] = node_->create_subscription<State>(
      base + "/state", rclcpp::QoS(10).transient_local(), [cache](State::SharedPtr message) {
        std::lock_guard<std::mutex> lock(cache->mutex);
        cache->messages[message->tunnel_id] = message;
        cache->received[message->tunnel_id] = std::chrono::steady_clock::now();
      });
  }
}

BT::PortsList SetTunnelGateAction::providedPorts()
{
  return {
    BT::InputPort<std::string>("tunnel_id", "Tunnel identifier"),
    BT::InputPort<bool>("open", false, "Requested gate state"),
    BT::InputPort<double>("timeout", 5.0, "Service and map update timeout in seconds")};
}

void SetTunnelGateAction::request(bool open)
{
  revisions_.fill(0);
  for (size_t i = 0; i < clients_.size(); ++i) {
    if (requested_) {
      clients_[i]->remove_pending_request(request_ids_[i]);
    }
    auto message = std::make_shared<Service::Request>();
    message->tunnel_id = tunnel_id_;
    message->open = open;
    auto pending = clients_[i]->async_send_request(message);
    request_ids_[i] = pending.request_id;
    futures_[i] = pending.future.share();
  }
  requested_ = true;
}

BT::NodeStatus SetTunnelGateAction::onStart()
{
  if (!getInput("tunnel_id", tunnel_id_) || tunnel_id_.empty()) {
    return BT::NodeStatus::FAILURE;
  }
  getInput("open", open_);
  getInput("timeout", timeout_);
  if (!std::isfinite(timeout_) || timeout_ <= 0) {
    return BT::NodeStatus::FAILURE;
  }
  requested_ = false;
  rollback_ = false;
  started_ = std::chrono::steady_clock::now();
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus SetTunnelGateAction::onRunning()
{
  if (
    std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count() > timeout_) {
    if (open_ && requested_ && !rollback_) {
      rollback_ = true;
      started_ = std::chrono::steady_clock::now();
      request(false);
      return BT::NodeStatus::RUNNING;
    }
    RCLCPP_ERROR(node_->get_logger(), "Gate request or applied map update timed out");
    onHalted();
    return BT::NodeStatus::FAILURE;
  }
  if (!requested_) {
    if (!clients_[0]->service_is_ready() || !clients_[1]->service_is_ready()) {
      return BT::NodeStatus::RUNNING;
    }
    request(open_);
    return BT::NodeStatus::RUNNING;
  }
  for (size_t i = 0; i < clients_.size(); ++i) {
    if (revisions_[i] == 0) {
      if (futures_[i].wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return BT::NodeStatus::RUNNING;
      }
      const auto response = futures_[i].get();
      if (!response->accepted) {
        if (open_ && !rollback_) {
          rollback_ = true;
          started_ = std::chrono::steady_clock::now();
          request(false);
          return BT::NodeStatus::RUNNING;
        }
        RCLCPP_ERROR(node_->get_logger(), "Gate rejected: %s", response->message.c_str());
        return BT::NodeStatus::FAILURE;
      }
      revisions_[i] = response->revision;
    }
    std::lock_guard<std::mutex> lock(feedback_[i]->mutex);
    const auto message = feedback_[i]->messages[tunnel_id_];
    if (
      !message || message->tunnel_id != tunnel_id_ || !message->applied ||
      !message->transform_valid || message->open != (rollback_ ? false : open_) ||
      message->applied_revision != revisions_[i] ||
      std::chrono::duration<double>(
        std::chrono::steady_clock::now() - feedback_[i]->received[tunnel_id_])
          .count() > 1.0) {
      return BT::NodeStatus::RUNNING;
    }
  }
  return rollback_ ? BT::NodeStatus::FAILURE : BT::NodeStatus::SUCCESS;
}

void SetTunnelGateAction::onHalted()
{
  if (!requested_) {
    return;
  }
  for (size_t i = 0; i < clients_.size(); ++i) {
    clients_[i]->remove_pending_request(request_ids_[i]);
    // This action opens the gate while parked outside, before navigation begins.
    if (open_) {
      auto message = std::make_shared<Service::Request>();
      message->tunnel_id = tunnel_id_;
      message->open = false;
      const auto pending = clients_[i]->async_send_request(message);
      clients_[i]->remove_pending_request(pending.request_id);
    }
  }
}

}  // namespace pb2025_sentry_behavior

#include "behaviortree_ros2/plugins.hpp"
CreateRosNodePlugin(pb2025_sentry_behavior::SetTunnelGateAction, "SetTunnelGate");
