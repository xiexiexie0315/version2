#pragma once
#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <thread>
#include "io/ros2/ros_gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
struct MpcOutput
{
  Plan plan{};
  Eigen::Vector4d aim = Eigen::Vector4d::Zero();
};
class MpcController
{
public:
  MpcController(const std::string & config, io::RosGimbal & gimbal)
  : planner_(config), gimbal_(gimbal), thread_([this] { run(); }) {}
  ~MpcController() { stop(); }
  void update(std::optional<Target> target, std::chrono::steady_clock::time_point stamp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target_ = std::move(target);
    stamp_ = stamp;
  }
  MpcOutput output() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return output_;
  }
  void stop()
  {
    quit_ = true;
    if (thread_.joinable()) {
      thread_.join();
      gimbal_.send(false, false, 0, 0, 0, 0, 0, 0);
    }
  }
private:
  Planner planner_;
  io::RosGimbal & gimbal_;
  mutable std::mutex mutex_;
  std::optional<Target> target_;
  std::chrono::steady_clock::time_point stamp_{};
  MpcOutput output_{};
  std::atomic<bool> quit_{false};
  std::thread thread_;
  void run()
  {
    using namespace std::chrono_literals;
    auto previous_mode = io::GimbalMode::IDLE;
    auto active_since = std::chrono::steady_clock::now();
    while (!quit_) {
      const auto tick = std::chrono::steady_clock::now();
      const auto mode = gimbal_.mode();
      if (mode != previous_mode) {
        active_since = tick;
        previous_mode = mode;
      }
      std::optional<Target> target;
      std::chrono::steady_clock::time_point stamp;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        target = target_;
        stamp = stamp_;
      }
      MpcOutput out;
      try {
        if (mode == io::GimbalMode::AUTO_AIM && stamp >= active_since &&
            tick >= stamp && tick-stamp < 100ms) {
          out.plan = planner_.plan(target, gimbal_.state().bullet_speed);
          if (out.plan.control) out.aim = planner_.debug_xyza;
        }
      } catch (const std::exception & e) {
        tools::logger()->warn("[MPC] Planning failed: {}", e.what());
      }
      if (quit_ || gimbal_.mode() != io::GimbalMode::AUTO_AIM ||
          std::chrono::steady_clock::now()-stamp >= 100ms) out = MpcOutput{};
      const auto & p = out.plan;
      gimbal_.send(p.control, p.fire, p.yaw, p.yaw_vel, p.yaw_acc,
                   p.pitch, p.pitch_vel, p.pitch_acc);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        output_ = out;
      }
      std::this_thread::sleep_until(tick+10ms);
    }
  }
};
} // namespace auto_aim
