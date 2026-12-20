#include "ros_gimbal.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "tools/logger.hpp"

using namespace std::chrono_literals;
namespace io
{
namespace
{
// Wire convention: forward/right/down. SP convention: forward/left/up.
// For C = diag(1, -1, -1), R_sp = C * R_wire * C.transpose().
// Quaternion storage on the wire is w,x,y,z; this keeps w,x and negates y,z.
// Convert before buffering/interpolation. Solver must not apply C a second time.
pb_rm_interfaces::msg::AutoAimData mcu_feedback_to_sp(
    pb_rm_interfaces::msg::AutoAimData feedback)
{
  feedback.q[2] = -feedback.q[2];
  feedback.q[3] = -feedback.q[3];
  feedback.yaw = -feedback.yaw;
  feedback.yaw_vel = -feedback.yaw_vel;
  feedback.pitch = -feedback.pitch;
  feedback.pitch_vel = -feedback.pitch_vel;
  return feedback;
}

pb_rm_interfaces::msg::AutoAimCmd sp_command_to_mcu(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc,
    float pitch, float pitch_vel, float pitch_acc)
{
  pb_rm_interfaces::msg::AutoAimCmd command;
  // Preserve the MCU's existing mode/fire arbitration and all units.
  command.mode = control ? (fire ? 2 : 1) : 0;
  command.yaw = -yaw;
  command.yaw_vel = -yaw_vel;
  command.yaw_acc = -yaw_acc;
  command.pitch = -pitch;
  command.pitch_vel = -pitch_vel;
  command.pitch_acc = -pitch_acc;
  return command;
}
}  // namespace

RosGimbal::RosGimbal() : node_(std::make_shared<rclcpp::Node>("sp_auto_aim"))
{
  publisher_ = node_->create_publisher<pb_rm_interfaces::msg::AutoAimCmd>("cmd_auto_aim", 10);
  subscription_ = node_->create_subscription<pb_rm_interfaces::msg::AutoAimData>(
    "serial/auto_aim", 10,
    std::bind(&RosGimbal::callback, this, std::placeholders::_1));
  executor_.add_node(node_);
  thread_ = std::thread([this] { executor_.spin(); });
  std::unique_lock<std::mutex> lock(mutex_);
  if (!feedback_cv_.wait_for(lock, 2s, [this] { return !samples_.empty(); })) {
    lock.unlock();
    executor_.cancel();
    thread_.join();
    throw std::runtime_error("No standpp serial/auto_aim feedback within 2s");
  }
  tools::logger()->info("[RosGimbal] First standpp feedback received.");
}
RosGimbal::~RosGimbal()
{
  { std::lock_guard<std::mutex> lock(mutex_); quit_ = true; }
  feedback_cv_.notify_all();
  executor_.cancel();
  if (thread_.joinable()) thread_.join();
}
void RosGimbal::callback(const pb_rm_interfaces::msg::AutoAimData::SharedPtr msg)
{
  const auto feedback = mcu_feedback_to_sp(*msg);
  Eigen::Quaterniond q(feedback.q[0], feedback.q[1], feedback.q[2], feedback.q[3]);
  const auto norm = q.norm();
  if (!q.coeffs().allFinite() || norm < 0.5 || norm > 1.5 ||
      !std::isfinite(feedback.yaw) || !std::isfinite(feedback.pitch) ||
      !std::isfinite(feedback.yaw_vel) || !std::isfinite(feedback.pitch_vel) ||
      !std::isfinite(feedback.bullet_speed)) return;

  // Both clocks are sampled here. Preserve standpp's host receive timestamp,
  // subtracting message age rather than treating ROS epoch time as steady time.
  const auto steady_now = std::chrono::steady_clock::now();
  const auto ros_now = node_->now();
  const auto age = ros_now - rclcpp::Time(feedback.header.stamp, ros_now.get_clock_type());
  const auto stamp = steady_now - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::nanoseconds(age.nanoseconds()));
  {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.emplace_back(q.normalized(), stamp);
    if (samples_.size() > 1000) samples_.pop_front();
    last_rx_ = stamp;
    state_ = {feedback.yaw, feedback.yaw_vel, feedback.pitch, feedback.pitch_vel,
              feedback.bullet_speed};
  }
  feedback_cv_.notify_all();
}
bool RosGimbal::feedback_fresh() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !samples_.empty() && std::chrono::steady_clock::now() - last_rx_ < 100ms;
}
GimbalMode RosGimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !samples_.empty() && std::chrono::steady_clock::now() - last_rx_ < 100ms
           ? GimbalMode::AUTO_AIM : GimbalMode::IDLE;
}
RosGimbal::State RosGimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}
std::string RosGimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE: return "IDLE";
    case GimbalMode::AUTO_AIM: return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF: return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF: return "BIG_BUFF";
    default: return "INVALID";
  }
}
Eigen::Quaterniond RosGimbal::q(std::chrono::steady_clock::time_point t)
{
  std::unique_lock<std::mutex> lock(mutex_);
  const bool ready = feedback_cv_.wait_for(lock, 200ms, [&] {
    return quit_ || (samples_.size() >= 2 && samples_.back().second >= t);
  });
  if (!ready || quit_ || samples_.empty() ||
      std::chrono::steady_clock::now() - last_rx_ >= 100ms)
    throw std::runtime_error("Timed out waiting for synchronized ROS quaternion");
  if (t < samples_.front().second) {
    if (samples_.front().second - t > 100ms)
      throw std::runtime_error("Image timestamp is outside IMU history");
    return samples_.front().first;
  }
  for (size_t i = 1; i < samples_.size(); ++i) {
    if (samples_[i].second < t) continue;
    const auto & a = samples_[i-1];
    const auto & b = samples_[i];
    const auto dt = std::chrono::duration<double>(b.second-a.second).count();
    if (dt <= 0) return b.first;
    const auto k = std::chrono::duration<double>(t-a.second).count()/dt;
    return a.first.slerp(std::clamp(k, 0.0, 1.0), b.first).normalized();
  }
  throw std::runtime_error("No bracketing ROS quaternion samples");
}
void RosGimbal::send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc,
                     float pitch, float pitch_vel, float pitch_acc)
{
  publisher_->publish(sp_command_to_mcu(
      control, fire, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc));
}
}  // namespace io
