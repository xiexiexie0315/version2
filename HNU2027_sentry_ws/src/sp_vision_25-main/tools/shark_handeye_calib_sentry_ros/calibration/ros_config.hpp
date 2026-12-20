#ifndef CALIBRATION_ROS_CONFIG_HPP
#define CALIBRATION_ROS_CONFIG_HPP
#include "ros_pose_source.hpp"
#include <yaml-cpp/yaml.h>
namespace calibration {
inline RosSourceConfig load_ros_config(const std::string & path)
{
  const auto root=YAML::LoadFile(path);
  if (root["transport"]["type"].as<std::string>("")!="ros2" ||
      root["imu_protocol"]["type"].as<std::string>("")!="ros2_auto_aim" ||
      root["attitude"]["source"].as<std::string>("")!="quaternion_wxyz")
    throw std::runtime_error("ROS version requires ros2 transport, ros2_auto_aim and quaternion_wxyz");
  if (root["ros"]["use_sim_time"].as<bool>(false))
    throw std::runtime_error("use_sim_time must be false for the camera's host timestamps");
  RosSourceConfig cfg;
  const auto ros=root["ros"];
  const auto capture=root["capture"];
  cfg.topic=ros["topic"].as<std::string>("/serial/auto_aim");
  cfg.expected_frame_id=ros["expected_frame_id"].as<std::string>("gimbal_pitch_odom");
  cfg.first_pose_timeout_ms=ros["first_pose_timeout_ms"].as<int>(3000);
  cfg.maximum_clock_jump_ms=ros["maximum_clock_jump_ms"].as<double>(20);
  cfg.future_tolerance_ms=ros["future_tolerance_ms"].as<double>(2);
  cfg.maximum_pose_age_ms=capture["maximum_pose_age_ms"].as<double>(100);
  cfg.maximum_stream_gap_ms=capture["maximum_stream_gap_ms"].as<double>(1000);
  return cfg;
}
}  // namespace calibration
#endif
