#include "attitude_convention.hpp"

#include <yaml-cpp/yaml.h>

#include <cctype>
#include <stdexcept>

namespace calibration {
namespace {

Eigen::Quaterniond axis_quaternion(char axis, double angle)
{
  switch (static_cast<char>(std::toupper(static_cast<unsigned char>(axis)))) {
    case 'X': return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX()));
    case 'Y': return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()));
    case 'Z': return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
    default: throw std::runtime_error("euler_order must contain only X, Y and Z");
  }
}

double angle_for_axis(char axis, double yaw, double pitch, double roll)
{
  switch (static_cast<char>(std::toupper(static_cast<unsigned char>(axis)))) {
    case 'X': return roll;
    case 'Y': return pitch;
    case 'Z': return yaw;
    default: throw std::runtime_error("euler_order must contain only X, Y and Z");
  }
}

}  // namespace

Eigen::Quaterniond euler_to_quaternion(
  double yaw_rad, double pitch_rad, double roll_rad,
  const AttitudeConvention & convention)
{
  if (convention.source != "euler_rad")
    throw std::runtime_error("cannot rebuild quaternion input using Euler sign conventions");
  if (convention.euler_order.size() != 3 ||
      (convention.sequence_type != "extrinsic" && convention.sequence_type != "intrinsic")) {
    throw std::runtime_error("unsupported attitude convention");
  }

  const double yaw = yaw_rad * convention.yaw_sign;
  const double pitch = pitch_rad * convention.pitch_sign;
  const double roll = roll_rad * convention.roll_sign;

  Eigen::Quaterniond result = Eigen::Quaterniond::Identity();
  // 内禀 (intrinsic) Z-Y'-X'' 对应右乘 Rz * Ry * Rx；
  // 外禀 (extrinsic) Z-Y-X 对应左乘 Rx * Ry * Rz。
  if (convention.sequence_type == "intrinsic") {
    for (const char axis : convention.euler_order) {
      result = result * axis_quaternion(
        axis, angle_for_axis(axis, yaw, pitch, roll));
    }
  } else {
    for (auto it = convention.euler_order.rbegin(); it != convention.euler_order.rend(); ++it) {
      result = result * axis_quaternion(
        *it, angle_for_axis(*it, yaw, pitch, roll));
    }
  }
  if (convention.reference_direction == "reference_to_body") {
    result = result.conjugate();
  } else if (convention.reference_direction != "body_to_reference") {
    throw std::runtime_error("reference_direction must be body_to_reference or reference_to_body");
  }
  return result.normalized();
}

AttitudeConvention load_attitude_convention(const std::string & yaml_path)
{
  const YAML::Node root = YAML::LoadFile(yaml_path);
  const YAML::Node node = root["attitude"] ? root["attitude"] : root;
  AttitudeConvention convention;
  if (node["source"]) convention.source = node["source"].as<std::string>();
  if (node["euler_order"] && node["euler_order"].IsScalar())
    convention.euler_order = node["euler_order"].as<std::string>();
  if (node["rotation_sequence_type"] && node["rotation_sequence_type"].IsScalar())
    convention.sequence_type = node["rotation_sequence_type"].as<std::string>();
  if (node["reference_direction"] && node["reference_direction"].IsScalar())
    convention.reference_direction = node["reference_direction"].as<std::string>();
  if (node["yaw_positive"] && node["yaw_positive"].IsScalar()) {
    const auto v = node["yaw_positive"].as<std::string>();
    if (v == "left") convention.yaw_sign = 1.0;
    else if (v == "right") convention.yaw_sign = -1.0;
  }
  if (node["pitch_positive"] && node["pitch_positive"].IsScalar()) {
    const auto v = node["pitch_positive"].as<std::string>();
    if (v == "down") convention.pitch_sign = 1.0;
    else if (v == "up") convention.pitch_sign = -1.0;
  }
  if (node["roll_positive"] && node["roll_positive"].IsScalar()) {
    const auto v = node["roll_positive"].as<std::string>();
    if (v == "right_tilt") convention.roll_sign = 1.0;
    else if (v == "left_tilt") convention.roll_sign = -1.0;
  }
  if (node["verified"] && node["verified"].IsScalar())
    convention.verified = node["verified"].as<bool>();
  return convention;
}

}  // namespace calibration
