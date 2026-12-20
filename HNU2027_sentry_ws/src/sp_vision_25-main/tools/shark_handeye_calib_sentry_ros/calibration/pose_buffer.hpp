#ifndef CALIBRATION_POSE_BUFFER_HPP
#define CALIBRATION_POSE_BUFFER_HPP
#include "imu_pose_protocol.hpp"
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <iterator>
#include <limits>
#include <mutex>
#include <string>
namespace calibration {
using Clock = std::chrono::steady_clock;
struct PoseSample {
  ImuPose raw;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Clock::time_point received_at;
  std::uint64_t receive_index = 0;
  // In ROS mode received_at is the header time mapped to steady_clock.
  // Actual callback arrival is stored separately; MCU time is unavailable.
  std::int64_t ros_header_stamp_ns=0, callback_ros_stamp_ns=0, callback_steady_ns=0;
  double message_age_ms=0;
  std::string topic, frame_id, publisher_gid;
};
class PoseBuffer {
public:
  void clear_on_reset()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    have_pose_ = false;
    history_.clear();
  }

  void push(const PoseSample & sample, bool valid)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = sample;
    have_pose_ = valid;
    if (valid) {
      history_.push_back(sample);
      while (history_.size() > 250) history_.pop_front();
    }
  }

  bool get_latest(PoseSample & out) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_pose_) return false;
    out = latest_;
    return true;
  }

  // Nearest 5A02 sample to the camera frame timestamp. No interpolation: the save gate
  // requires the gimbal to be still, so the nearest raw sample is exact and keeps
  // N.txt and N.pose.json describing the very same MCU packet.
  bool lookup_nearest(Clock::time_point target_t, double max_age_ms,
                      PoseSample & out, double & dt_ms) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_pose_ || history_.empty()) return false;

    auto it = std::lower_bound(
      history_.begin(), history_.end(), target_t,
      [](const PoseSample & s, Clock::time_point t) { return s.received_at < t; });

    const PoseSample * best = nullptr;
    double best_abs = std::numeric_limits<double>::infinity();
    auto consider = [&](const PoseSample & s) {
      const double dt =
        std::chrono::duration<double, std::milli>(target_t - s.received_at).count();
      if (std::abs(dt) < best_abs) {
        best_abs = std::abs(dt);
        best = &s;
        dt_ms = dt;
      }
    };
    if (it != history_.end()) consider(*it);
    if (it != history_.begin()) consider(*(it - 1));
    if (best == nullptr) return false;
    out = *best;
    return best_abs <= max_age_ms;
  }

  // Max rotation (deg) of every valid sample inside [now - window_ms, now] relative to the
  // newest sample. Used as the stillness gate.
  void motion_within(Clock::time_point target, double window_ms,
                     double & max_deg, int & count, bool & covered) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    max_deg = 0;
    count = 0;
    covered = false;
    if (!have_pose_ || history_.empty()) return;
    const auto end = std::upper_bound(history_.begin(), history_.end(), target,
      [](Clock::time_point t, const PoseSample & sample) { return t < sample.received_at; });
    if (end == history_.begin()) return;
    const auto & latest = *(end-1);
    if (target-latest.received_at > std::chrono::milliseconds(100)) return;
    const auto start = target-std::chrono::microseconds(static_cast<long long>(window_ms*1000));
    auto newer = latest.received_at;
    for (auto it=std::make_reverse_iterator(end); it!=history_.rend(); ++it) {
      if (newer-it->received_at > std::chrono::milliseconds(100)) return;
      newer = it->received_at;
      const double dot = std::clamp(std::abs(latest.q.dot(it->q)), 0.0, 1.0);
      max_deg = std::max(max_deg, 2*std::acos(dot)*57.29577951308232);
      ++count;
      if (it->received_at <= start) { covered = true; return; }
    }
  }

private:
  mutable std::mutex mutex_;
  bool have_pose_ = false;
  PoseSample latest_;
  std::deque<PoseSample> history_;
};

}  // namespace calibration
#endif
