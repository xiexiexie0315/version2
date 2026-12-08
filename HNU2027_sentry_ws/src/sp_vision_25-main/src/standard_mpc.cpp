#include <chrono>
#include <optional>
#include <opencv2/opencv.hpp>
#include "io/camera.hpp"
#include "io/ros2/ros_gimbal.hpp"
#include "tasks/auto_aim/mpc_controller.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/recorder.hpp"

int run(int argc, char * argv[])
{
  const std::string keys =
    "{help h usage ? | | 输出命令行参数说明}"
    "{@config-path | configs/standard_mpc.yaml | 自瞄配置路径}";
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) { cli.printMessage(); return 0; }
  const auto config = cli.get<std::string>(0);
  if (!cli.check() || config.empty()) { cli.printErrors(); return 1; }
  try {
    tools::Exiter exiter;
    // Validate the algorithms/configuration before opening hardware.
    auto_aim::YOLO yolo(config, false);
    auto_aim::Solver solver(config);
    auto_aim::Tracker tracker(config, solver);
    io::RosGimbal gimbal;
    io::Camera camera(config);
    tools::Recorder recorder;
    auto_aim::MpcController controller(config, gimbal);
    auto last_mode = io::GimbalMode::IDLE;
    while (!exiter.exit()) {
      cv::Mat img;
      std::chrono::steady_clock::time_point stamp;
      try {
        camera.read(img, stamp);
        if (img.empty()) throw std::runtime_error("Empty camera frame");
        const auto q = gimbal.q(stamp);
        const auto mode = gimbal.mode();
        if (mode != last_mode) {
          tools::logger()->info("Switch to {}", gimbal.str(mode));
          tracker.reset();
          last_mode = mode;
        }
        recorder.record(img, q, stamp);
        if (mode != io::GimbalMode::AUTO_AIM) {
          controller.update(std::nullopt, stamp);
          continue;
        }
        solver.set_R_gimbal2world(q);
        auto armors = yolo.detect(img);
        const auto targets = tracker.track(armors, stamp);
        controller.update(targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front()), stamp);
      } catch (const std::exception & e) {
        controller.update(std::nullopt, std::chrono::steady_clock::now());
        tools::logger()->warn("[AutoAim] Frame skipped: {}", e.what());
      }
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[AutoAim] Startup/runtime failure: {}", e.what());
    return 1;
  }
  return 0;
}

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> pointers;
  for (auto & arg : args) pointers.push_back(arg.data());
  const auto result = run(static_cast<int>(pointers.size()), pointers.data());
  rclcpp::shutdown();
  return result;
}
