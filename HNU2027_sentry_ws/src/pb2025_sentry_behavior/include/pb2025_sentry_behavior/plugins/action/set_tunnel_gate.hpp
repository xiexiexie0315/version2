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

#ifndef PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__SET_TUNNEL_GATE_HPP_
#define PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__SET_TUNNEL_GATE_HPP_

#include <array>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "pb_rm_interfaces/msg/tunnel_gate_state.hpp"
#include "pb_rm_interfaces/srv/set_tunnel_gate.hpp"

namespace pb2025_sentry_behavior
{

class SetTunnelGateAction : public BT::StatefulActionNode
{
public:
  SetTunnelGateAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  using Service = pb_rm_interfaces::srv::SetTunnelGate;
  using State = pb_rm_interfaces::msg::TunnelGateState;
  struct Feedback
  {
    std::mutex mutex;
    std::map<std::string, State::SharedPtr> messages;
    std::map<std::string, std::chrono::steady_clock::time_point> received;
  };
  void request(bool open);
  rclcpp::Node::SharedPtr node_;
  std::array<rclcpp::Client<Service>::SharedPtr, 2> clients_;
  std::array<rclcpp::Subscription<State>::SharedPtr, 2> subscriptions_;
  std::array<std::shared_ptr<Feedback>, 2> feedback_;
  std::array<rclcpp::Client<Service>::SharedFuture, 2> futures_;
  std::array<int64_t, 2> request_ids_{};
  std::array<uint64_t, 2> revisions_{};
  std::chrono::steady_clock::time_point started_;
  std::string tunnel_id_;
  double timeout_{5.0};
  bool open_{false}, requested_{false}, rollback_{false};
};

}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__SET_TUNNEL_GATE_HPP_
