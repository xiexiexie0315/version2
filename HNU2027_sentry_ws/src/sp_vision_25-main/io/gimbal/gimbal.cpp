#include "gimbal.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>
#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;
namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  serial_.setPort(tools::read<std::string>(yaml, "com_port"));
  serial_.setBaudrate(yaml["baud_rate"] ? yaml["baud_rate"].as<uint32_t>() : 115200);
  auto timeout = serial::Timeout::simpleTimeout(10);
  serial_.setTimeout(timeout);
  serial_.open();
  thread_ = std::thread(&Gimbal::read_thread, this);
  std::unique_lock<std::mutex> lock(mutex_);
  if (!feedback_cv_.wait_for(lock, 2s, [this] { return !samples_.empty(); })) {
    lock.unlock();
    quit_ = true;
    thread_.join();
    serial_.close();
    throw std::runtime_error("No valid 43-byte SP feedback within 2s; check port and firmware protocol");
  }
  tools::logger()->info("[Gimbal] First valid SP feedback received.");
}
Gimbal::~Gimbal()
{
  quit_ = true;
  feedback_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  serial_.close();
}
bool Gimbal::feedback_fresh() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !samples_.empty() && std::chrono::steady_clock::now() - last_rx_ < 100ms;
}
GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !samples_.empty() && std::chrono::steady_clock::now() - last_rx_ < 100ms
           ? mode_ : GimbalMode::IDLE;
}
GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}
std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE: return "IDLE";
    case GimbalMode::AUTO_AIM: return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF: return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF: return "BIG_BUFF";
    default: return "INVALID";
  }
}
Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  std::unique_lock<std::mutex> lock(mutex_);
  const bool ready = feedback_cv_.wait_for(lock, 200ms, [&] {
    return quit_ || (samples_.size() >= 2 && samples_.back().second >= t);
  });
  if (!ready || quit_ || samples_.empty() ||
      std::chrono::steady_clock::now() - last_rx_ >= 100ms)
    throw std::runtime_error("Timed out waiting for synchronized SP quaternion");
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
  throw std::runtime_error("No bracketing SP quaternion samples");
}
void Gimbal::send(io::VisionToGimbal command)
{
  const bool finite = std::isfinite(command.yaw) && std::isfinite(command.yaw_vel) &&
    std::isfinite(command.yaw_acc) && std::isfinite(command.pitch) &&
    std::isfinite(command.pitch_vel) && std::isfinite(command.pitch_acc);
  if (!finite || command.mode > 2) command = VisionToGimbal{};
  command.head[0] = 'S'; command.head[1] = 'P';
  command.crc16 = tools::get_crc16(reinterpret_cast<uint8_t *>(&command), sizeof(command)-2);
  try {
    std::shared_lock<std::shared_mutex> lock(serial_mutex_);
    if (serial_.write(reinterpret_cast<uint8_t *>(&command), sizeof(command)) != sizeof(command))
      tools::logger()->warn("[Gimbal] Short serial write");
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Write failed: {}", e.what());
  }
}
void Gimbal::send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc,
                  float pitch, float pitch_vel, float pitch_acc)
{
  VisionToGimbal command{};
  command.mode = control ? (fire ? 2 : 1) : 0;
  command.yaw = yaw; command.yaw_vel = yaw_vel; command.yaw_acc = yaw_acc;
  command.pitch = pitch; command.pitch_vel = pitch_vel; command.pitch_acc = pitch_acc;
  send(command);
}
void Gimbal::read_thread()
{
  std::vector<uint8_t> buffer;
  while (!quit_) {
    try {
      uint8_t chunk[256];
      size_t count;
      {
        std::shared_lock<std::shared_mutex> lock(serial_mutex_);
        count = serial_.read(chunk, std::max<size_t>(1, std::min<size_t>(serial_.available(), sizeof(chunk))));
      }
      buffer.insert(buffer.end(), chunk, chunk+count);
      while (buffer.size() >= 2) {
        if (buffer[0] != 'S' || buffer[1] != 'P') { buffer.erase(buffer.begin()); continue; }
        if (buffer.size() < sizeof(GimbalToVision)) break;
        if (!tools::check_crc16(buffer.data(), sizeof(GimbalToVision))) {
          buffer.erase(buffer.begin()); continue;
        }
        GimbalToVision frame{};
        std::memcpy(&frame, buffer.data(), sizeof(frame));
        buffer.erase(buffer.begin(), buffer.begin()+sizeof(frame));
        Eigen::Quaterniond q(frame.q[0], frame.q[1], frame.q[2], frame.q[3]);
        const auto norm = q.norm();
        if (!q.coeffs().allFinite() || norm < 0.5 || norm > 1.5 ||
            !std::isfinite(frame.yaw) || !std::isfinite(frame.pitch) ||
            !std::isfinite(frame.yaw_vel) || !std::isfinite(frame.pitch_vel) ||
            !std::isfinite(frame.bullet_speed)) continue;
        const auto t = std::chrono::steady_clock::now();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          samples_.emplace_back(q.normalized(), t);
          if (samples_.size() > 1000) samples_.pop_front();
          last_rx_ = t;
          state_ = {frame.yaw, frame.yaw_vel, frame.pitch, frame.pitch_vel,
                    frame.bullet_speed, frame.bullet_count};
          mode_ = frame.mode <= 3 ? static_cast<GimbalMode>(frame.mode) : GimbalMode::IDLE;
        }
        feedback_cv_.notify_all();
      }
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Read failed: {}", e.what());
      buffer.clear();
      { std::lock_guard<std::mutex> lock(mutex_); mode_ = GimbalMode::IDLE; samples_.clear(); }
      reconnect();
    }
  }
}
void Gimbal::reconnect()
{
  for (int i=0; i<10 && !quit_; ++i) {
    try {
      std::unique_lock<std::shared_mutex> lock(serial_mutex_);
      serial_.close();
      serial_.open();
      return;
    } catch (const std::exception &) {
      for (int j=0; j<10 && !quit_; ++j) std::this_thread::sleep_for(100ms);
    }
  }
}
} // namespace io
