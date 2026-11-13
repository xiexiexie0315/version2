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

#include "pb2025_sentry_behavior/pb2025_sentry_behavior_server.hpp"

#include <chrono>
#include <cmath>
#include <sstream>

#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pb_rm_interfaces/msg/buff.hpp"
#include "pb_rm_interfaces/msg/event_data.hpp"
#include "pb_rm_interfaces/msg/game_robot_hp.hpp"
#include "pb_rm_interfaces/msg/game_status.hpp"
#include "pb_rm_interfaces/msg/ground_robot_position.hpp"
#include "pb_rm_interfaces/msg/rfid_status.hpp"
#include "pb_rm_interfaces/msg/robot_status.hpp"
namespace pb2025_sentry_behavior
{
namespace
{
int64_t steady_ms()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

bool valid_pose(const std::string & pose)
{
  double x, y, yaw;
  char first, second;
  std::istringstream input(pose);
  return (input >> x >> first >> y >> second >> yaw) &&
         first == ';' && second == ';' && (input >> std::ws).eof() &&
         std::isfinite(x) && std::isfinite(y) && std::isfinite(yaw);
}

struct PointTask
{
  bool occupy{false};
  bool through_tunnel{false};
  bool fallback{false};
};

bool parse_task(const std::string & payload, PointTask & task)
{
  std::istringstream input(payload);
  std::string operation, route, fallback, extra;
  input >> operation >> route >> fallback >> extra;
  if ((operation != "occupy" && operation != "retreat") ||
    (route != "bypass" && route != "tunnel") ||
    (!fallback.empty() && (route != "tunnel" || fallback != "fallback_bypass")) ||
    !extra.empty())
  {
    return false;
  }
  task = {operation == "occupy", route == "tunnel", fallback == "fallback_bypass"};
  return true;
}
}  // namespace

template <typename T>
void SentryBehaviorServer::subscribe(
  const std::string & topic, const std::string & bb_key, const rclcpp::QoS & qos)
{
  auto sub = node()->create_subscription<T>(
    topic, qos,
    [this, bb_key](const typename T::SharedPtr msg) { globalBlackboard()->set(bb_key, *msg); });
  subscriptions_.push_back(sub);
}

SentryBehaviorServer::SentryBehaviorServer(const rclcpp::NodeOptions & options)
: TreeExecutionServer(options)
{
  node()->declare_parameter("use_cout_logger", false);
  node()->get_parameter("use_cout_logger", use_cout_logger_);

  point_task_enabled_ = node()->declare_parameter("point_task.enabled", false);
  initial_pose_ = node()->declare_parameter<std::string>("point_task.initial_pose", "");
  center_pose_ = node()->declare_parameter<std::string>("point_task.center_pose", "");
  tunnel_id_ = node()->declare_parameter<std::string>("point_task.tunnel_id", "");
  if (point_task_enabled_) {
    if (!valid_pose(initial_pose_) || !valid_pose(center_pose_) || tunnel_id_.empty()) {
      throw std::invalid_argument("point_task requires initial_pose, center_pose and tunnel_id");
    }
    navigation_ready_sub_ = node()->create_subscription<std_msgs::msg::Bool>(
      "/tunnel/navigation_ready", 1, [this](std_msgs::msg::Bool::ConstSharedPtr ready) {
        navigation_ready_at_ = ready->data ? steady_ms() : 0;
      });
  }

  subscribe<pb_rm_interfaces::msg::EventData>("referee/event_data", "referee_eventData");
  subscribe<pb_rm_interfaces::msg::GameRobotHP>("referee/all_robot_hp", "referee_allRobotHP");
  subscribe<pb_rm_interfaces::msg::GameStatus>("referee/game_status", "referee_gameStatus");
  subscribe<pb_rm_interfaces::msg::GroundRobotPosition>(
    "referee/ground_robot_position", "referee_groundRobotPosition");
  subscribe<pb_rm_interfaces::msg::RfidStatus>("referee/rfid_status", "referee_rfidStatus");
  subscribe<pb_rm_interfaces::msg::RobotStatus>("referee/robot_status", "referee_robotStatus");
  subscribe<pb_rm_interfaces::msg::Buff>("referee/buff", "referee_buff");

  auto detector_qos = rclcpp::SensorDataQoS();
  subscribe<auto_aim_interfaces::msg::Armors>("detector/armors", "detector_armors", detector_qos);
  auto tracker_qos = rclcpp::SensorDataQoS();
  subscribe<auto_aim_interfaces::msg::Target>("tracker/target", "tracker_target", tracker_qos);

  auto costmap_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  subscribe<nav_msgs::msg::OccupancyGrid>(
    "global_costmap/costmap", "nav_globalCostmap", costmap_qos);
}

SentryBehaviorServer::~SentryBehaviorServer()
{
  joinExecutionThread();
}

bool SentryBehaviorServer::onGoalReceived(
  const std::string & tree_name, const std::string & payload)
{
  RCLCPP_INFO(
    node()->get_logger(), "onGoalReceived with tree name '%s' with payload '%s'", tree_name.c_str(),
    payload.c_str());
  if (point_task_enabled_) {
    PointTask task;
    const auto ready_at = navigation_ready_at_.load();
    if (tree_name != "rmul_2027" || !parse_task(payload, task) ||
      ready_at == 0 || steady_ms() - ready_at > 500)
    {
      return false;
    }
    return !tree_active_.exchange(true);
  }
  return tree_name != "rmul_2027";
}

void SentryBehaviorServer::onTreeCreated(BT::Tree & tree)
{
  if (treeName() == "rmul_2027") {
    PointTask task;
    if (!parse_task(goalPayload(), task)) {
      throw std::invalid_argument("invalid point task payload");
    }
    point_task_blackboard_ = tree.rootBlackboard();
    point_task_blackboard_->set("goal_pose", task.occupy ? center_pose_ : initial_pose_);
    point_task_blackboard_->set("route", std::string(task.through_tunnel ? "tunnel" : "bypass"));
    point_task_blackboard_->set("tunnel_id", tunnel_id_);
    point_task_blackboard_->set("tunnel_direction",
      std::string(task.occupy ? "entry_to_exit" : "exit_to_entry"));
    point_task_blackboard_->set("allow_bypass", task.fallback);
  }
  if (use_cout_logger_) {
    logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
  }
  tick_count_ = 0;
}

std::optional<BT::NodeStatus> SentryBehaviorServer::onLoopAfterTick(BT::NodeStatus /*status*/)
{
  ++tick_count_;
  return std::nullopt;
}

std::optional<std::string> SentryBehaviorServer::onTreeExecutionCompleted(
  BT::NodeStatus status, bool was_cancelled)
{
  RCLCPP_INFO(
    node()->get_logger(), "onTreeExecutionCompleted with status=%d (canceled=%d) after %d ticks",
    static_cast<int>(status), was_cancelled, tick_count_);
  logger_cout_.reset();
  std::string result = treeName() +
                       " tree completed with status=" + std::to_string(static_cast<int>(status)) +
                       " after " + std::to_string(tick_count_) + " ticks";
  if (point_task_blackboard_) {
    std::string tunnel_reason;
    if (point_task_blackboard_->get("tunnel_reason", tunnel_reason)) {
      result += " tunnel=" + tunnel_reason;
    }
    point_task_blackboard_.reset();
    // Require a new measured readiness update before accepting the next task.
    navigation_ready_at_ = 0;
  }
  tree_active_ = false;
  return result;
}

}  // namespace pb2025_sentry_behavior

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto action_server = std::make_shared<pb2025_sentry_behavior::SentryBehaviorServer>(options);

  RCLCPP_INFO(action_server->node()->get_logger(), "Starting SentryBehaviorServer");

  rclcpp::executors::MultiThreadedExecutor exec(
    rclcpp::ExecutorOptions(), 0, false, std::chrono::milliseconds(250));
  exec.add_node(action_server->node());
  exec.spin();
  exec.remove_node(action_server->node());

  rclcpp::shutdown();
}
