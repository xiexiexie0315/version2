#ifndef CALIBRATION_POSE_STREAM_HPP
#define CALIBRATION_POSE_STREAM_HPP
#include <chrono>
#include <cstdint>
namespace calibration {
// A receive counter is local, not an MCU sequence. The wire has no reset flag.
class PoseStreamGuard {
public:
  using Clock = std::chrono::steady_clock;
  enum class Result { accepted, duplicate, reference_lost };
  explicit PoseStreamGuard(double maximum_gap_ms = 1000) : maximum_gap_ms_(maximum_gap_ms) {}
  Result observe(std::uint32_t timestamp, Clock::time_point received)
  {
    if (lost_) return Result::reference_lost;
    if (have_sample_) {
      const auto delta = std::uint32_t(timestamp - last_timestamp_);
      const double host_gap = std::chrono::duration<double, std::milli>(received-last_received_).count();
      if (delta > 0x7FFFFFFFU || delta > maximum_gap_ms_ || host_gap > maximum_gap_ms_) {
        lost_ = true;
        return Result::reference_lost;
      }
      if (delta == 0) return Result::duplicate;
    }
    have_sample_ = true;
    last_timestamp_ = timestamp;
    last_received_ = received;
    ++receive_index_;
    return Result::accepted;
  }
  void invalidate() { lost_ = true; }
  bool lost() const { return lost_; }
  std::uint64_t receive_index() const { return receive_index_; }
private:
  bool have_sample_ = false, lost_ = false;
  std::uint32_t last_timestamp_ = 0;
  std::uint64_t receive_index_ = 0;
  Clock::time_point last_received_{};
  double maximum_gap_ms_;
};
}  // namespace calibration
#endif
