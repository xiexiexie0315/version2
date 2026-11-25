#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/msgs/twist.pb.h>
#include <ignition/transport/Node.hh>
#include <ros_gz_bridge/convert.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "rmoss_gz_base/fold_controller.hpp"
#include "rmoss_gz_base/gz_joint_position_actuator.hpp"
#include "rmoss_gz_base/hnu2027_robot_base_node.hpp"

namespace rmoss_gz_base
{
class Hnu2027RobotBaseNode : public rclcpp::Node
{
public:
  Hnu2027RobotBaseNode()
  : Node("robot_base")
  {
    const auto robot_name = declare_parameter<std::string>("robot_name", "hnu2027_sentry");
    const auto model = "/model/" + robot_name;
    const auto world_name = declare_parameter<std::string>("world_name", "default");
    const auto feedback_from_bridge = declare_parameter("feedback_from_bridge", false);
    const auto timeout = declare_parameter("command_timeout", 0.3);
    if (!std::isfinite(timeout) || timeout <= 0.0) {
      throw std::invalid_argument("command_timeout must be finite and positive");
    }
    const auto unfolded = declare_parameter("unfolded_position", 0.0);
    const auto folded = declare_parameter("folded_position", 1.5707963267948966);
    const auto tolerance = declare_parameter("fold_tolerance", 0.03);
    drive_ = transport_.Advertise<ignition::msgs::Twist>(model + "/cmd_vel");
    if (!feedback_from_bridge) {
      joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("chassis_odometry_gt", 10);
    }
    posture_pub_ = create_publisher<std_msgs::msg::UInt8>("tunnel/posture_state", 10);
    auto fold = std::make_shared<FoldController>(
      std::make_shared<JointPositionActuator>(transport_, model + "/joint/fold_roll/cmd_pos"),
      unfolded, folded, tolerance);
    posture_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "tunnel/posture", 10, [fold](std_msgs::msg::UInt8::ConstSharedPtr msg) {
        fold->command(msg->data);
      });
    const auto joint_state_topic = feedback_from_bridge ?
      "/world/" + world_name + "/model/" + robot_name + "/joint_state" :
      model + "/joint_state";
    transport_.Subscribe<ignition::msgs::Model>(joint_state_topic,
      [this, fold](const ignition::msgs::Model & message) {
        sensor_msgs::msg::JointState state;
        ros_gz_bridge::convert_gz_to_ros(message, state);
        if (joint_pub_) {
          joint_pub_->publish(state);
        }
        for (size_t index = 0; index < state.name.size() && index < state.position.size(); ++index) {
          if (state.name[index] == "fold_roll") {
            std_msgs::msg::UInt8 posture;
            posture.data = fold->posture_state(state.position[index]);
            posture_pub_->publish(posture);
          }
        }
      });
    if (!feedback_from_bridge) {
      transport_.Subscribe<ignition::msgs::Odometry>(
        model + "/odometry", [this](const ignition::msgs::Odometry & message) {
          nav_msgs::msg::Odometry odometry;
          ros_gz_bridge::convert_gz_to_ros(message, odometry);
          odom_pub_->publish(odometry);
        });
    }

    velocity_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        if (std::isfinite(message->linear.x) && std::isfinite(message->linear.y) &&
          std::isfinite(message->angular.z))
        {
          ignition::msgs::Twist command;
          command.mutable_linear()->set_x(message->linear.x);
          command.mutable_linear()->set_y(message->linear.y);
          command.mutable_angular()->set_z(message->angular.z);
          drive_.Publish(command);
          last_command_ = std::chrono::steady_clock::now();
        }
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(30), [this, timeout]() {
        if (std::chrono::steady_clock::now() - last_command_ > std::chrono::duration<double>(timeout)) {
          drive_.Publish(ignition::msgs::Twist());
        }
      });

    for (const auto * joint : {"big_yaw", "small_yaw", "pitch"}) {
      auto actuator = std::make_shared<JointPositionActuator>(
        transport_, model + "/joint/" + joint + "/cmd_pos");
      const std::string name = joint;
      const auto lower = declare_parameter(name + ".lower", name == "pitch" ? -0.34906585 :
        name == "small_yaw" ? -1.74532925 : -1e16);
      const auto upper = declare_parameter(name + ".upper", name == "pitch" ? 0.523598776 :
        name == "small_yaw" ? 1.74532925 : 1e16);
      if (!std::isfinite(lower) || !std::isfinite(upper) || lower > upper) {
        throw std::invalid_argument("Invalid joint limits for " + name);
      }
      positions_.push_back(create_subscription<std_msgs::msg::Float64>(
        std::string("joint/") + joint + "/cmd_pos", 10,
        [actuator, lower, upper](std_msgs::msg::Float64::ConstSharedPtr msg) {
          if (std::isfinite(msg->data)) {
            actuator->set(std::max(lower, std::min(upper, msg->data)));
          }
        }));
    }
  }

  ~Hnu2027RobotBaseNode() override
  {
    drive_.Publish(ignition::msgs::Twist());
  }

private:
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr posture_pub_;
  ignition::transport::Node transport_;
  ignition::transport::Node::Publisher drive_;
  std::chrono::steady_clock::time_point last_command_{};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr posture_sub_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr> positions_;
  rclcpp::TimerBase::SharedPtr timer_;
};
rclcpp::Node::SharedPtr make_hnu2027_robot_base()
{
  return std::make_shared<Hnu2027RobotBaseNode>();
}
}  // namespace rmoss_gz_base
