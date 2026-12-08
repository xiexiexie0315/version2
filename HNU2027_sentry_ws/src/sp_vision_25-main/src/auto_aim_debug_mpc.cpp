#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/ros2/ros_gimbal.hpp"
#include "tasks/auto_aim/mpc_controller.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard_mpc.yaml | 位置参数，yaml配置文件路径 }";

int run(int argc, char * argv[])
{
  try {
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  io::RosGimbal gimbal;
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::MpcController controller(config_path, gimbal);
  auto last_mode = io::GimbalMode::IDLE;
  auto t0 = std::chrono::steady_clock::now();
  uint16_t last_bullet_count = gimbal.state().bullet_count;

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  while (!exiter.exit()) {
    try {
    camera.read(img, t);
    if (img.empty()) throw std::runtime_error("Empty camera frame");
    auto q = gimbal.q(t);
    const auto mode = gimbal.mode();
    if (mode != last_mode) { tracker.reset(); last_mode = mode; }
    if (mode != io::GimbalMode::AUTO_AIM) {
      controller.update(std::nullopt, t);
      if (cv::waitKey(1) == 'q') break;
      continue;
    }

    solver.set_R_gimbal2world(q);
    auto armors = yolo.detect(img);
    auto targets = tracker.track(armors, t);
    controller.update(targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front()), t);
    const auto output = controller.output();
    const auto gs = gimbal.state();
    nlohmann::json data;
    data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);
    data["gimbal_yaw"] = gs.yaw; data["gimbal_pitch"] = gs.pitch;
    data["gimbal_yaw_vel"] = gs.yaw_vel; data["gimbal_pitch_vel"] = gs.pitch_vel;
    data["target_yaw"] = output.plan.target_yaw; data["target_pitch"] = output.plan.target_pitch;
    data["plan_yaw"] = output.plan.yaw; data["plan_pitch"] = output.plan.pitch;
    data["plan_yaw_vel"] = output.plan.yaw_vel; data["plan_pitch_vel"] = output.plan.pitch_vel;
    data["plan_yaw_acc"] = output.plan.yaw_acc; data["plan_pitch_acc"] = output.plan.pitch_acc;
    data["fire"] = output.plan.fire;
    data["bullet_count"] = gs.bullet_count;
    data["fired"] = gs.bullet_count != last_bullet_count;
    last_bullet_count = gs.bullet_count;
    if (!targets.empty()) {
      data["target_z"] = targets.front().ekf_x()[4];
      data["target_vz"] = targets.front().ekf_x()[5];
    }
    data["w"] = targets.empty() ? 0.0 : targets.front().ekf_x()[7];
    plotter.plot(data);

    if (!targets.empty()) {
      auto target = targets.front();

      // 当前帧target更新后
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      if (output.plan.control) {
        const auto & aim_xyza = output.aim;
        auto image_points = solver.reproject_armor(
          aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 0, 255});
      }
    }

    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(1);
    if (key == 'q') break;
    } catch (const std::exception & e) {
      controller.update(std::nullopt, std::chrono::steady_clock::now());
      tools::logger()->warn("[Debug] Frame skipped: {}", e.what());
    }
  }

  controller.stop();

  return 0;
  } catch (const std::exception & e) {
    tools::logger()->error("[Debug] Startup/runtime failure: {}", e.what());
    return 1;
  }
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
