#ifndef CALIBRATION_POSE_RECORD_HPP
#define CALIBRATION_POSE_RECORD_HPP
#include "imu_pose_protocol.hpp"
#include "pose_buffer.hpp"
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace calibration {
inline Eigen::Quaterniond validated_quaternion(const Eigen::Quaterniond & q)
{
  const double norm = q.norm();
  if (!q.coeffs().allFinite() || !std::isfinite(norm) || norm < 0.9 || norm > 1.1)
    throw std::runtime_error("invalid quaternion (expected wxyz, norm 0.9..1.1)");
  return q.normalized();
}
// MCU feedback uses forward/right/down. SP uses forward/left/up.
// Convert once at the receive boundary, like sp_vision RosGimbal::mcu_feedback_to_sp():
// q = [w,x,-y,-z] and yaw/pitch (plus their velocities) are negated.
// Do not apply this conversion again in the solver or runtime.
inline Eigen::Quaterniond mcu_quaternion_to_sp(const Eigen::Quaterniond & q)
{
  return Eigen::Quaterniond(q.w(), q.x(), -q.y(), -q.z());
}
inline ImuPose mcu_pose_to_sp(const ImuPose & wire)
{
  ImuPose sp = wire;
  sp.q_wxyz[2] = -sp.q_wxyz[2];
  sp.q_wxyz[3] = -sp.q_wxyz[3];
  sp.yaw_rad = -sp.yaw_rad;
  sp.yaw_velocity_rad_s = -sp.yaw_velocity_rad_s;
  sp.pitch_rad = -sp.pitch_rad;
  sp.pitch_velocity_rad_s = -sp.pitch_velocity_rad_s;
  return sp;
}
inline Eigen::Quaterniond pose_quaternion(const ImuPose & pose)
{
  return validated_quaternion({pose.q_wxyz[0], pose.q_wxyz[1], pose.q_wxyz[2], pose.q_wxyz[3]});
}
// ZYX display only. Never reconstruct the received attitude from these angles.
inline Eigen::Vector3d display_ypr(const Eigen::Quaterniond & input)
{
  const auto R = validated_quaternion(input).toRotationMatrix();
  return {std::atan2(R(1,0), R(0,0)),
          std::asin(std::clamp(-R(2,0), -1.0, 1.0)),
          std::atan2(R(2,1), R(2,2))};
}
inline nlohmann::json pose_record(const ImuPose & raw, std::uint64_t receive_index,
                                    std::int64_t received_ns, bool verified)
{
  const auto sp = mcu_pose_to_sp(raw);
  const auto q = pose_quaternion(sp);
  return {{"schema_version", 2}, {"protocol", "sentry_5a02"},
    {"attitude_source", "quaternion_wxyz"}, {"attitude_frame", "sp_flu"},
    {"raw_q_wxyz", raw.q_wxyz},
    {"q_wxyz", {q.w(), q.x(), q.y(), q.z()}},
    {"sample_time_ms", raw.sample_time_ms}, {"received_index", receive_index},
    {"received_steady_timestamp_ns", received_ns},
    {"yaw_rad", sp.yaw_rad}, {"pitch_rad", sp.pitch_rad},
    {"yaw_velocity_rad_s", sp.yaw_velocity_rad_s},
    {"pitch_velocity_rad_s", sp.pitch_velocity_rad_s},
    {"bullet_speed_m_s", raw.bullet_speed_m_s},
    {"attitude_convention_verified", verified}};
}
inline Eigen::Quaterniond quaternion_from_record(const nlohmann::json & j)
{
  const bool serial=j.at("schema_version")==2 && j.at("protocol")=="sentry_5a02";
  const bool ros=j.at("schema_version")==3 && j.at("protocol")=="ros2_auto_aim";
  if ((!serial && !ros) || j.at("attitude_source") != "quaternion_wxyz")
    throw std::runtime_error("pose JSON has an unsupported schema/protocol/source");
  if (ros && (!j.at("sample_time_ms").is_null() ||
              j.at("ros_header_stamp_ns").get<std::int64_t>()<=0 ||
              j.at("pose_steady_timestamp_ns").get<std::int64_t>()<=0))
    throw std::runtime_error("ROS record must preserve ROS time and mark MCU time unavailable");
  const auto values = j.at("q_wxyz").get<std::vector<double>>();
  if (values.size() != 4) throw std::runtime_error("q_wxyz must contain four values");
  return validated_quaternion({values[0], values[1], values[2], values[3]});
}
inline nlohmann::json ros_pose_record(const PoseSample & pose, bool verified)
{
  const auto q=validated_quaternion(pose.q);
  const auto sp=mcu_pose_to_sp(pose.raw);
  const auto pose_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
    pose.received_at.time_since_epoch()).count();
  return {{"schema_version",3},{"protocol","ros2_auto_aim"},{"transport","ros2"},
    {"message_type","pb_rm_interfaces/msg/AutoAimData"},{"topic",pose.topic},
    {"frame_id",pose.frame_id},{"publisher_gid",pose.publisher_gid},{"attitude_source","quaternion_wxyz"},
    {"attitude_frame","sp_flu"},
    {"raw_q_wxyz",pose.raw.q_wxyz},{"q_wxyz",{q.w(),q.x(),q.y(),q.z()}},
    {"sample_time_ms",nullptr},{"mcu_sample_time_ms",nullptr},{"crc8",nullptr},{"crc16",nullptr},
    {"received_index",pose.receive_index},{"ros_header_stamp_ns",pose.ros_header_stamp_ns},
    {"callback_ros_stamp_ns",pose.callback_ros_stamp_ns},
    {"received_steady_timestamp_ns",pose.callback_steady_ns},
    {"pose_steady_timestamp_ns",pose_ns},{"message_age_at_callback_ms",pose.message_age_ms},
    {"stamp_semantics","bridge_host_publish_time_use_sim_time_false"},
    {"yaw_rad",sp.yaw_rad},{"pitch_rad",sp.pitch_rad},
    {"yaw_velocity_rad_s",sp.yaw_velocity_rad_s},
    {"pitch_velocity_rad_s",sp.pitch_velocity_rad_s},
    {"bullet_speed_m_s",pose.raw.bullet_speed_m_s},
    {"attitude_convention_verified",verified}};
}
}  // namespace calibration
#endif
