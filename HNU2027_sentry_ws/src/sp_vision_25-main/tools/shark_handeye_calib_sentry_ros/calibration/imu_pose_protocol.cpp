#include "imu_pose_protocol.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace calibration {
namespace {
std::uint32_t u32(const std::uint8_t * p)
{
  return std::uint32_t(p[0]) | std::uint32_t(p[1]) << 8 |
         std::uint32_t(p[2]) << 16 | std::uint32_t(p[3]) << 24;
}
float f32(const std::uint8_t * p)
{
  const auto bits = u32(p);
  float result;
  static_assert(sizeof(result) == 4);
  std::memcpy(&result, &bits, 4);
  return result;
}
}
std::uint8_t crc8(const std::uint8_t * data, std::size_t size)
{
  std::uint8_t crc = 0xFF;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc & 1) ? (crc >> 1) ^ 0x8C : crc >> 1;
  }
  return crc;
}
std::uint16_t crc16(const std::uint8_t * data, std::size_t size)
{
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
  }
  return crc;
}
void ImuPoseParser::reset() { buffer_.clear(); stats_ = {}; }
void ImuPoseParser::push(
  const std::uint8_t * data, std::size_t size, std::vector<ImuPose> & poses)
{
  if (size == 0) return;
  stats_.bytes_seen += size;
  buffer_.insert(buffer_.end(), data, data + size);
  while (!buffer_.empty()) {
    const auto head = std::find(buffer_.begin(), buffer_.end(), 0x5A);
    buffer_.erase(buffer_.begin(), head);
    if (buffer_.size() < 4) return;
    if (crc8(buffer_.data(), 3) != buffer_[3]) {
      ++stats_.bad_crc8;
      buffer_.erase(buffer_.begin());
      continue;
    }
    const std::size_t length = std::size_t(buffer_[1]) + 6;
    if (buffer_[1] < 4 || length > 128 || (buffer_[2] == 2 && length != kFrameSize)) {
      ++stats_.invalid_length;
      buffer_.erase(buffer_.begin());
      continue;
    }
    if (buffer_.size() < length) return;
    const auto expected = std::uint16_t(buffer_[length-2]) |
                          std::uint16_t(buffer_[length-1]) << 8;
    if (crc16(buffer_.data(), length-2) != expected) {
      ++stats_.bad_crc16;
      buffer_.erase(buffer_.begin());
      continue;
    }
    if (buffer_[2] != 2) {
      ++stats_.other_frames;
    } else {
      ImuPose pose;
      pose.sample_time_ms = u32(buffer_.data()+4);
      double norm2 = 0;
      bool valid = true;
      for (int i = 0; i < 4; ++i) {
        pose.q_wxyz[i] = f32(buffer_.data()+8+4*i);
        norm2 += double(pose.q_wxyz[i]) * pose.q_wxyz[i];
        valid = valid && std::isfinite(pose.q_wxyz[i]);
      }
      pose.yaw_rad = f32(buffer_.data()+24);
      pose.yaw_velocity_rad_s = f32(buffer_.data()+28);
      pose.pitch_rad = f32(buffer_.data()+32);
      pose.pitch_velocity_rad_s = f32(buffer_.data()+36);
      pose.bullet_speed_m_s = f32(buffer_.data()+40);
      valid = valid && norm2 >= 0.81 && norm2 <= 1.21 &&
        std::isfinite(pose.yaw_rad) && std::isfinite(pose.pitch_rad) &&
        std::isfinite(pose.yaw_velocity_rad_s) && std::isfinite(pose.pitch_velocity_rad_s) &&
        std::isfinite(pose.bullet_speed_m_s);
      // Zero bullet speed is legal before the first referee shooting event.
      if (valid) { ++stats_.frames_ok; poses.push_back(pose); }
      else ++stats_.invalid_payload;
    }
    buffer_.erase(buffer_.begin(), buffer_.begin()+length);
  }
}
}  // namespace calibration
