#ifndef CALIBRATION_ROS_TIME_MAPPER_HPP
#define CALIBRATION_ROS_TIME_MAPPER_HPP
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace calibration {
// ROS header = bridge publish-side host time, NOT MCU time or IMU exposure time.
// This class has no ROS dependency so clock failures can be tested deterministically.
class RosTimeMapper {
public:
  enum class State { accepted, duplicate, invalid, stale, future, reference_lost };
  struct Result {
    State state;
    std::int64_t pose_steady_ns = 0;
    double age_ms = 0;
  };
  RosTimeMapper(double max_age_ms=100, double max_gap_ms=1000,
                double max_clock_jump_ms=20, double future_tolerance_ms=2)
  : max_age_ms_(max_age_ms), max_gap_ms_(max_gap_ms),
    max_clock_jump_ms_(max_clock_jump_ms), future_tolerance_ms_(future_tolerance_ms)
  {
    if (!std::isfinite(max_age_ms) || max_age_ms<=0 || !std::isfinite(max_gap_ms) ||
        max_gap_ms<=max_age_ms || !std::isfinite(max_clock_jump_ms) || max_clock_jump_ms<=0 ||
        !std::isfinite(future_tolerance_ms) || future_tolerance_ms<0)
      throw std::invalid_argument("invalid ROS clock thresholds");
  }
  Result observe(std::int64_t header_ns, std::int64_t callback_ros_ns,
                 std::int64_t callback_steady_ns)
  {
    if (lost_) return {State::reference_lost};
    if (header_ns<=0 || callback_ros_ns<=0 || callback_steady_ns<=0) return {State::invalid};
    const double age_ms = double(callback_ros_ns-header_ns)/1e6;
    const auto offset = callback_ros_ns-callback_steady_ns;
    if (have_sample_ &&
        (std::abs(double(offset-last_offset_))/1e6 > max_clock_jump_ms_ ||
         callback_steady_ns<last_callback_ns_ ||
         double(callback_steady_ns-last_callback_ns_)/1e6>max_gap_ms_)) {
      invalidate("host clock jump or long callback gap");
      return {State::reference_lost};
    }
    if (age_ms < -future_tolerance_ms_) return {State::future,0,age_ms};
    if (age_ms>max_age_ms_) return {State::stale,0,age_ms};
    if (have_sample_ && header_ns<last_header_ns_) {
      invalidate("ROS header stamp moved backwards");
      return {State::reference_lost};
    }
    if (have_sample_ && header_ns==last_header_ns_) return {State::duplicate,0,age_ms};
    const auto pose_ns=callback_steady_ns-(callback_ros_ns-header_ns);
    if (have_sample_ && pose_ns<=last_pose_ns_) {
      invalidate("converted pose time is not increasing");
      return {State::reference_lost};
    }
    have_sample_=true;
    last_header_ns_=header_ns;
    last_callback_ns_=callback_steady_ns;
    last_offset_=offset;
    last_pose_ns_=pose_ns;
    return {State::accepted,pose_ns,age_ms};
  }
  bool check_silence(std::int64_t now_ns)
  {
    if (!lost_ && have_sample_ && double(now_ns-last_callback_ns_)/1e6>max_gap_ms_)
      invalidate("no fresh ROS pose within maximum_stream_gap_ms");
    return lost_;
  }
  void invalidate(const std::string & reason) { lost_=true; reason_=reason; }
  bool lost() const { return lost_; }
  const std::string & reason() const { return reason_; }
private:
  double max_age_ms_, max_gap_ms_, max_clock_jump_ms_, future_tolerance_ms_;
  bool have_sample_=false, lost_=false;
  std::int64_t last_header_ns_=0, last_callback_ns_=0, last_offset_=0, last_pose_ns_=0;
  std::string reason_;
};
}  // namespace calibration
#endif
