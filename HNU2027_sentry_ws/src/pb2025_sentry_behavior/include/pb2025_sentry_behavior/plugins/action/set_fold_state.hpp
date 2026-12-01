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

#ifndef PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__SET_FOLD_STATE_HPP_
#define PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__SET_FOLD_STATE_HPP_

#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "behaviortree_ros2/ros_node_params.hpp"
#include "example_interfaces/msg/float32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rmoss_interfaces/msg/fold_cmd.hpp"
#include "rmoss_interfaces/msg/fold_state.hpp"

namespace pb2025_sentry_behavior
{

class SetFoldStateAction : public BT::StatefulActionNode
{
public:
  SetFoldStateAction(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params);
  static BT::PortsList providedPorts();
  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  struct Feedback
  {
    std::mutex mutex;
    rmoss_interfaces::msg::FoldState::SharedPtr message;
    std::chrono::steady_clock::time_point received;
  };
  void stop();
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<Feedback> feedback_;
  rclcpp::Publisher<rmoss_interfaces::msg::FoldCmd>::SharedPtr publisher_;
  rclcpp::Subscription<rmoss_interfaces::msg::FoldState>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_pub_;
  rclcpp::Publisher<example_interfaces::msg::Float32>::SharedPtr spin_pub_;
  std::chrono::steady_clock::time_point started_, sent_at_;
  double timeout_{10.0};
  bool folded_{false}, sent_{false};
  uint8_t tid_{0};
};

}  // namespace pb2025_sentry_behavior

#endif  // PB2025_SENTRY_BEHAVIOR__PLUGINS__ACTION__SET_FOLD_STATE_HPP_
