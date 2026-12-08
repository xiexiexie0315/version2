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

#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pb2025_sentry_behavior/custom_types.hpp"
#include "pb_rm_interfaces/msg/buff.hpp"
#include "pb_rm_interfaces/msg/event_data.hpp"
#include "pb_rm_interfaces/msg/game_robot_hp.hpp"
#include "pb_rm_interfaces/msg/game_status.hpp"
#include "pb_rm_interfaces/msg/ground_robot_position.hpp"
#include "pb_rm_interfaces/msg/rfid_status.hpp"
#include "pb_rm_interfaces/msg/robot_status.hpp"
namespace pb2025_sentry_behavior
{

template<typename T>
void SentryBehaviorServer::subscribe(
  const std::string & topic, const std::string & bb_key, const rclcpp::QoS & qos)
{
  globalBlackboard()->set(bb_key + "_received", false);
  auto sub = node()->create_subscription<T>(
    topic, qos,
    [this, bb_key](const typename T::SharedPtr msg) {
      globalBlackboard()->set(bb_key, *msg);
      globalBlackboard()->set(bb_key + "_received", true);
    });
  subscriptions_.push_back(sub);
}

SentryBehaviorServer::SentryBehaviorServer(const rclcpp::NodeOptions & options)
: TreeExecutionServer(options)
{
  node()->declare_parameter("use_cout_logger", false);
  node()->get_parameter("use_cout_logger", use_cout_logger_);

  node()->declare_parameter("navigation_task.enabled", false);
  node()->declare_parameter("navigation_task.use_tunnel", true);
  node()->declare_parameter("navigation_task.tunnel_id", "own_tunnel");
  node()->declare_parameter("navigation_task.goal", "");
  node()->declare_parameter("navigation_task.supply_pose", "");
  node()->declare_parameter("match_navigation.game_progress", 4);
  node()->declare_parameter("match_navigation.preparation_progress", 1);
  node()->declare_parameter("match_navigation.min_remain_time", 0);
  node()->declare_parameter("match_navigation.max_remain_time", 420);
  node()->declare_parameter("match_navigation.return.hp_min", 200);
  node()->declare_parameter("match_navigation.return.ammo_min", 0);
  node()->declare_parameter("match_navigation.return.heat_max", 350);
  node()->declare_parameter("match_navigation.recover.hp_min", 350);
  node()->declare_parameter("match_navigation.recover.ammo_min", 0);
  node()->declare_parameter("match_navigation.recover.heat_max", 250);
  globalBlackboard()->set("match_first_departure_pending", true);
  globalBlackboard()->set("match_resupplying", false);
  node()->declare_parameter("tunnel_navigation.speed_limit", 0.3);
  node()->declare_parameter("tunnel_navigation.posture_timeout", 20.0);
  node()->declare_parameter("tunnel_navigation.gate_timeout", 5.0);
  node()->declare_parameter("tunnel_navigation.behavior_tree", "");
  node()->declare_parameter("tunnel_navigation.posture_cmd_topic", "robot_base/posture_cmd");
  node()->declare_parameter("tunnel_navigation.posture_state_topic", "robot_base/posture_state");
  node()->declare_parameter("tunnel_navigation.stop_topic", "cmd_vel_nav2_result");
  node()->declare_parameter("tunnel_navigation.speed_limit_topic", "speed_limit");
  node()->declare_parameter("tunnel_navigation.gate_cmd_topic", "tunnel_gate/cmd");
  node()->declare_parameter("tunnel_navigation.global_costmap_gate", "global_costmap/tunnel_gate");
  node()->declare_parameter("tunnel_navigation.local_costmap_gate", "local_costmap/tunnel_gate");
  node()->declare_parameter("tunnel_navigation.own_tunnel.fold_pose", "");
  node()->declare_parameter("tunnel_navigation.own_tunnel.unfold_pose", "");
  node()->declare_parameter("tunnel_navigation.enemy_tunnel.fold_pose", "");
  node()->declare_parameter("tunnel_navigation.enemy_tunnel.unfold_pose", "");
  stop_pub_ = node()->create_publisher<geometry_msgs::msg::Twist>(
    node()->get_parameter("tunnel_navigation.stop_topic").as_string(), 10);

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

SentryBehaviorServer::~SentryBehaviorServer() {joinExecutionThread();}

bool SentryBehaviorServer::onGoalReceived(
  const std::string & tree_name, const std::string & payload)
{
  RCLCPP_INFO(
    node()->get_logger(), "onGoalReceived with tree name '%s' with payload '%s'", tree_name.c_str(),
    payload.c_str());
  if (tree_name == "rmul_2027" || tree_name == "navigate_once_2027") {
    const auto id = node()->get_parameter("navigation_task.tunnel_id").as_string();
    if (node()->get_parameter("navigation_task.goal").as_string().empty() ||
      (tree_name == "rmul_2027" &&
      node()->get_parameter("navigation_task.supply_pose").as_string().empty()))
    {
      RCLCPP_ERROR(
        node()->get_logger(),
        "Set navigation_task.goal (central pose) and supply_pose for rmul_2027; "
        "navigate_once_2027 requires goal only");
      return false;
    }
    return node()->get_parameter("navigation_task.enabled").as_bool() &&
           (id == "own_tunnel" || id == "enemy_tunnel");
  }
  return true;
}

void SentryBehaviorServer::onTreeCreated(BT::Tree & tree)
{
  if (use_cout_logger_) {
    logger_cout_ = std::make_shared<BT::StdCoutLogger>(tree);
  }
  if (treeName() == "rmul_2027" || treeName() == "navigate_once_2027") {
    const auto blackboard = tree.rootBlackboard();
    const auto text = [this](const std::string & name) {
        return node()->get_parameter(name).as_string();
      };
    const auto id = text("navigation_task.tunnel_id");
    if (treeName() == "rmul_2027") {
      blackboard->set(
        "supply_pose",
        BT::convertFromString<geometry_msgs::msg::PoseStamped>(
          text("navigation_task.supply_pose")));
      for (const auto & key : {
          "game_progress", "preparation_progress", "min_remain_time", "max_remain_time"})
      {
        blackboard->set(
          key, node()->get_parameter(std::string("match_navigation.") + key).as_int());
      }
      for (const auto & phase : {"return", "recover"}) {
        for (const auto & key : {"hp_min", "ammo_min", "heat_max"}) {
          blackboard->set(
            std::string(phase) + "_" + key,
            node()->get_parameter(std::string("match_navigation.") + phase + "." + key).as_int());
        }
      }
    }
    blackboard->set(
      "use_tunnel", node()->get_parameter("navigation_task.use_tunnel").as_bool());
    blackboard->set("tunnel_id", id);
    blackboard->set(
      "final_goal",
      BT::convertFromString<geometry_msgs::msg::PoseStamped>(text("navigation_task.goal")));
    for (const auto & key : {"fold_pose", "unfold_pose"}) {
      if (!node()->get_parameter("navigation_task.use_tunnel").as_bool()) {
        break;
      }
      blackboard->set(
        key, BT::convertFromString<geometry_msgs::msg::PoseStamped>(
          text("tunnel_navigation." + id + "." + key)));
    }
    for (const auto & key : {"speed_limit", "posture_timeout", "gate_timeout"}) {
      blackboard->set(
        key, node()->get_parameter(std::string("tunnel_navigation.") + key).as_double());
    }
    for (const auto & key : {"stop_topic", "speed_limit_topic", "behavior_tree"}) {
      blackboard->set(key, text(std::string("tunnel_navigation.") + key));
    }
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
  if (treeName() == "rmul_2027" || treeName() == "navigate_once_2027") {
    stop_pub_->publish(geometry_msgs::msg::Twist());
  }
  logger_cout_.reset();
  std::string result = treeName() +
    " tree completed with status=" + std::to_string(static_cast<int>(status)) +
    " after " + std::to_string(tick_count_) + " ticks";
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
