#include "imu_pose_protocol.hpp"
#include "pose_record.hpp"
#include "pose_stream.hpp"
#include "serial/serial.h"
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace {
volatile std::sig_atomic_t stop_requested = 0;
void on_signal(int) { stop_requested = 1; }
}
int main(int argc, char ** argv)
{
  try {
    std::string config = "configs/calibration_session.yaml", port_override;
    double duration = 0;
    for (int i=1; i<argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") {
        std::cout << "imu_view [--session-config FILE] [--port DEVICE] [--duration SECONDS]\n"
                     "Receive-only 5A/02 USB pose viewer. Does not open a camera or send commands.\n";
        return 0;
      }
      if (i+1 >= argc) throw std::runtime_error("missing option value: " + arg);
      if (arg == "--session-config") config = argv[++i];
      else if (arg == "--port") port_override = argv[++i];
      else if (arg == "--duration") duration = std::stod(argv[++i]);
      else throw std::runtime_error("unknown option: " + arg);
    }
    const auto yaml = YAML::LoadFile(config);
    if (yaml["imu_protocol"]["type"].as<std::string>("") != "sentry_5a02")
      throw std::runtime_error("expected imu_protocol.type=sentry_5a02");
    const auto t = yaml["transport"];
    if (t["type"].as<std::string>("") != "usb_cdc_raw" || t["data_bits"].as<int>(8) != 8 ||
        t["parity"].as<std::string>("none") != "none" || t["stop_bits"].as<int>(1) != 1)
      throw std::runtime_error("transport must be usb_cdc_raw, 8N1");
    const std::string device = port_override.empty() ? t["port"].as<std::string>() : port_override;
    const int baud = t["baud_rate"].as<int>(115200);
    if (baud <= 0 || duration < 0) throw std::runtime_error("invalid baud rate/duration");
    serial::Serial serial;
    serial.setPort(device);
    serial.setBaudrate(baud);
    auto timeout = serial::Timeout::simpleTimeout(10);
    serial.setTimeout(timeout);
    serial.open();
    serial.setDTR(true);
    serial.setRTS(true);
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);
    std::cout << "RX ONLY " << device << " @ " << baud
              << " 8N1; q order=wxyz; q/yaw/pitch converted to SP FLU; Ctrl+C to quit\n";
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    auto last_report = start, last_pose = start;
    std::uint64_t last_count = 0, accepted = 0;
    calibration::ImuPose latest;
    calibration::ImuPoseParser parser;
    calibration::PoseStreamGuard guard(yaml["capture"]["maximum_stream_gap_ms"].as<double>(1000));
    bool have_pose = false;
    while (!stop_requested) {
      std::vector<std::uint8_t> bytes;
      serial.read(bytes, std::max<std::size_t>(1, std::min<std::size_t>(serial.available(), 1024)));
      const auto now = Clock::now();
      std::vector<calibration::ImuPose> poses;
      parser.push(bytes, poses);
      for (const auto & pose : poses) {
        const auto state = guard.observe(pose.sample_time_ms, now);
        if (state == calibration::PoseStreamGuard::Result::reference_lost) {
          std::cerr << "REFERENCE LOST (clock rollback/long gap). Restart viewer and use a new capture session.\n";
          return 3;
        }
        if (state == calibration::PoseStreamGuard::Result::duplicate) continue;
        // Convert once at the serial receive boundary (MCU FRD -> SP FLU).
        latest = calibration::mcu_pose_to_sp(pose);
        last_pose = now;
        have_pose = true;
        ++accepted;
      }
      const double report_dt = std::chrono::duration<double>(now-last_report).count();
      if (report_dt >= 0.5) {
        const auto & st = parser.stats();
        std::cout << std::fixed << std::setprecision(2)
          << "rate=" << (accepted-last_count)/report_dt << "Hz ok=" << st.frames_ok
          << " other=" << st.other_frames << " crc8=" << st.bad_crc8 << " crc16=" << st.bad_crc16
          << " bad_len=" << st.invalid_length << " bad_payload=" << st.invalid_payload;
        if (!have_pose) std::cout << " NO POSE bytes=" << st.bytes_seen;
        else {
          const auto q = calibration::pose_quaternion(latest);
          const Eigen::Vector3d ypr = calibration::display_ypr(q) * (180.0/3.14159265358979323846);
          double norm2 = 0;
          for (float v : latest.q_wxyz) norm2 += double(v)*v;
          const double age = std::chrono::duration<double, std::milli>(now-last_pose).count();
          std::cout << " mcu_ms=" << latest.sample_time_ms << " age=" << age << "ms"
            << (age > 100 ? " STALE" : " FRESH") << "\n  q_wxyz=[" << std::setprecision(7)
            << q.w() << "," << q.x() << "," << q.y() << "," << q.z() << "] raw_norm="
            << std::sqrt(norm2) << "\n  ZYX_from_q_deg=[" << ypr.transpose()
            << "] yaw/pitch_deg=[" << latest.yaw_rad*57.295779513
            << "," << latest.pitch_rad*57.295779513 << "]\n  yaw/pitch_vel_rad_s=["
            << latest.yaw_velocity_rad_s << "," << latest.pitch_velocity_rad_s
            << "] bullet_speed_m_s=" << latest.bullet_speed_m_s;
        }
        std::cout << std::endl;
        last_report = now;
        last_count = accepted;
      }
      if (duration > 0 && std::chrono::duration<double>(now-start).count() >= duration)
        return have_pose && now-last_pose < std::chrono::milliseconds(100) ? 0 : 2;
    }
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "[FAIL] " << e.what() << '\n';
    return 2;
  }
}
