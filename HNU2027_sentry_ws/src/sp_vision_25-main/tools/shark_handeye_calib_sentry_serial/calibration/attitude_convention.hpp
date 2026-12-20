#ifndef CALIBRATION__ATTITUDE_CONVENTION_HPP
#define CALIBRATION__ATTITUDE_CONVENTION_HPP

#include <Eigen/Geometry>
#include <string>

namespace calibration {

struct AttitudeConvention {
  std::string source = "euler_rad";  // historical data only; live input is quaternion_wxyz
  std::string euler_order = "ZYX";
  std::string sequence_type = "intrinsic";
  std::string reference_direction = "body_to_reference";
  // 右手 FLU (X前, Y左, Z上) 下各轴符号：
  // yaw 左正=+1/右正=-1；pitch 低头正=+1/抬头正=-1；roll 右倾正=+1/左倾正=-1
  double yaw_sign = 1.0;
  double pitch_sign = -1.0;
  double roll_sign = -1.0;
  bool verified = false;
};

Eigen::Quaterniond euler_to_quaternion(
  double yaw_rad, double pitch_rad, double roll_rad,
  const AttitudeConvention & convention);

AttitudeConvention load_attitude_convention(const std::string & yaml_path);

}  // namespace calibration

#endif  // CALIBRATION__ATTITUDE_CONVENTION_HPP
