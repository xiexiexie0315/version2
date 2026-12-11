#ifndef IO__ROS_GIMBAL_HPP
#define IO__ROS_GIMBAL_HPP

#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include "pb_rm_interfaces/msg/auto_aim_cmd.hpp"
#include "pb_rm_interfaces/msg/auto_aim_data.hpp"
#include "io/gimbal/gimbal.hpp"  // Reuse the existing mode enum, not the serial object.

namespace io
{
class RosGimbal
{
public:
  struct State
  {
    float yaw;
    float yaw_vel;
    float pitch;
    float pitch_vel;
    float bullet_speed;
  };
  RosGimbal();
  ~RosGimbal();
  GimbalMode mode() const;
  State state() const;
  bool feedback_fresh() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);
  void send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc,
            float pitch, float pitch_vel, float pitch_acc);

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<pb_rm_interfaces::msg::AutoAimCmd>::SharedPtr publisher_;
  rclcpp::Subscription<pb_rm_interfaces::msg::AutoAimData>::SharedPtr subscription_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  mutable std::mutex mutex_;
  std::condition_variable feedback_cv_;
  bool quit_ = false;
  State state_{};
  std::chrono::steady_clock::time_point last_rx_{};
  std::deque<std::pair<Eigen::Quaterniond, std::chrono::steady_clock::time_point>> samples_;
  void callback(const pb_rm_interfaces::msg::AutoAimData::SharedPtr msg);
};
}  // namespace io
#endif  // IO__ROS_GIMBAL_HPP
