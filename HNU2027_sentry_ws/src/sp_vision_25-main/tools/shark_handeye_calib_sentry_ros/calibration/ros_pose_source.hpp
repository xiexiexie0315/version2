#ifndef CALIBRATION_ROS_POSE_SOURCE_HPP
#define CALIBRATION_ROS_POSE_SOURCE_HPP
#include "pose_buffer.hpp"
#include "ros_time_mapper.hpp"
#include <rclcpp/rclcpp.hpp>
#include <pb_rm_interfaces/msg/auto_aim_data.hpp>
#include <condition_variable>
#include <array>
#include <mutex>
#include <thread>

namespace calibration {
struct RosSourceConfig {
  std::string topic="/serial/auto_aim";
  std::string expected_frame_id="gimbal_pitch_odom";
  std::string node_name="handeye_pose_receiver";
  double maximum_pose_age_ms=100, maximum_stream_gap_ms=1000;
  double maximum_clock_jump_ms=20, future_tolerance_ms=2;
  int first_pose_timeout_ms=3000;
};
struct RosSourceStats {
  std::uint64_t received=0, accepted=0, invalid=0, stale=0, future=0, duplicate=0;
  std::size_t publishers=0;
  bool reference_lost=false;
  std::string fault;
};
class RosPoseSource {
public:
  RosPoseSource(const RosSourceConfig & config, PoseBuffer & buffer);
  ~RosPoseSource();
  bool wait_for_first_pose();
  RosSourceStats stats() const;
  bool lost() const { return stats().reference_lost; }
  const RosSourceConfig & config() const { return config_; }
private:
  void callback(const pb_rm_interfaces::msg::AutoAimData::SharedPtr msg,
                const rclcpp::MessageInfo & info);
  void watchdog();
  void fault_locked(const std::string & reason);
  RosSourceConfig config_;
  PoseBuffer & buffer_;
  RosTimeMapper mapper_;
  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<pb_rm_interfaces::msg::AutoAimData>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread thread_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  RosSourceStats stats_;
  bool have_publisher_gid_=false;
  std::array<std::uint8_t,RMW_GID_STORAGE_SIZE> publisher_gid_{};
};
}  // namespace calibration
#endif
