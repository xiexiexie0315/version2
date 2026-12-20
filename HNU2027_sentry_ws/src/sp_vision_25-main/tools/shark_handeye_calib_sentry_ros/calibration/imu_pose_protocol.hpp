#ifndef CALIBRATION__IMU_POSE_PROTOCOL_HPP
#define CALIBRATION__IMU_POSE_PROTOCOL_HPP
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace calibration {
// sentary26.9-friction uplink 0x02. No version, flags, MCU sequence or reset bit.
struct ImuPose {
  std::uint32_t sample_time_ms = 0;
  std::array<float, 4> q_wxyz{};
  float yaw_rad = 0, yaw_velocity_rad_s = 0;
  float pitch_rad = 0, pitch_velocity_rad_s = 0;
  float bullet_speed_m_s = 0;
};
struct ParserStats {
  std::uint64_t bytes_seen = 0, frames_ok = 0, other_frames = 0;
  std::uint64_t invalid_length = 0, bad_crc8 = 0, bad_crc16 = 0, invalid_payload = 0;
};
std::uint8_t crc8(const std::uint8_t * data, std::size_t size);
std::uint16_t crc16(const std::uint8_t * data, std::size_t size);
class ImuPoseParser {
public:
  void push(const std::uint8_t * data, std::size_t size, std::vector<ImuPose> & poses);
  void push(const std::vector<std::uint8_t> & data, std::vector<ImuPose> & poses)
  { push(data.data(), data.size(), poses); }
  const ParserStats & stats() const { return stats_; }
  void reset();
  static constexpr std::size_t kFrameSize = 46;
private:
  std::vector<std::uint8_t> buffer_;
  ParserStats stats_;
};
}  // namespace calibration
#endif
