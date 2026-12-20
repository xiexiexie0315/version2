#include "attitude_convention.hpp"
#include "imu_pose_protocol.hpp"
#include "pose_stream.hpp"
#include "pose_record.hpp"
#include "pose_buffer.hpp"

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "serial/serial.h"

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace {

struct CameraConfig {
  int cols = 0;
  int rows = 0;
  double spacing_mm = 0.0;
  std::string board_type = "symmetric_circles";
  cv::Mat camera_matrix;
  cv::Mat distortion;
  int width=1624, height=1240;
};

struct SessionConfig {
  std::string port = "/dev/ttyACM0";
  int baud_rate = 115200;
  double maximum_pose_age_ms = 100.0;
  double maximum_stream_gap_ms = 1000.0;
  double stable_duration_ms = 300.0;
  calibration::AttitudeConvention attitude;
};

using calibration::PoseSample;
using calibration::PoseBuffer;

struct BoardObservation {
  bool found = false;
  double reprojection_rms = std::numeric_limits<double>::infinity();
  std::vector<cv::Point2f> image_points;
};

struct PreviewState {
  bool found = false;
  double reprojection_rms = std::numeric_limits<double>::infinity();
  double detect_ms = 0.0;
  std::vector<cv::Point2f> image_points;
  Clock::time_point updated_at{};
};

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

CameraConfig load_camera_config(const std::string & path)
{
  const YAML::Node yaml = YAML::LoadFile(path);
  CameraConfig cfg;
  cfg.width = yaml["image_width"].as<int>(1624);
  cfg.height = yaml["image_height"].as<int>(1240);
  cfg.cols = yaml["pattern_cols"].as<int>();
  cfg.rows = yaml["pattern_rows"].as<int>();
  cfg.spacing_mm = yaml["center_distance_mm"].as<double>();
  if (yaml["board_type"] && yaml["board_type"].IsScalar())
    cfg.board_type = yaml["board_type"].as<std::string>();
  const auto camera_data = yaml["camera_matrix"].as<std::vector<double>>();
  const auto distortion_data = yaml["distort_coeffs"].as<std::vector<double>>();
  if (camera_data.size() != 9 || distortion_data.empty())
    throw std::runtime_error("camera_matrix or distort_coeffs is invalid");
  cfg.camera_matrix = cv::Mat(3, 3, CV_64F);
  std::copy(camera_data.begin(), camera_data.end(), cfg.camera_matrix.ptr<double>());
  cfg.distortion = cv::Mat(distortion_data).reshape(1, 1).clone();
  if (cfg.cols < 3 || cfg.rows < 3 || cfg.spacing_mm <= 0.0)
    throw std::runtime_error("invalid calibration board dimensions");
  return cfg;
}

SessionConfig load_session_config(const std::string & path)
{
  const YAML::Node root = YAML::LoadFile(path);
  SessionConfig cfg;
  const YAML::Node transport = root["transport"];
  const YAML::Node protocol = root["imu_protocol"];
  const YAML::Node capture = root["capture"];
  if (transport && transport["port"]) cfg.port = transport["port"].as<std::string>();
  if (transport && transport["baud_rate"]) cfg.baud_rate = transport["baud_rate"].as<int>();
  if (!transport || transport["type"].as<std::string>("") != "usb_cdc_raw" ||
      transport["data_bits"].as<int>(8) != 8 || transport["parity"].as<std::string>("none") != "none" ||
      transport["stop_bits"].as<int>(1) != 1)
    throw std::runtime_error("transport must be usb_cdc_raw, 8N1");
  if (!protocol || protocol["type"].as<std::string>("") != "sentry_5a02")
    throw std::runtime_error("imu_protocol.type must be sentry_5a02; old 0x72 config is incompatible");
  if (!root["attitude"] || root["attitude"]["source"].as<std::string>("") != "quaternion_wxyz")
    throw std::runtime_error("attitude.source must be quaternion_wxyz");
  if (capture && capture["maximum_pose_age_ms"])
    cfg.maximum_pose_age_ms = capture["maximum_pose_age_ms"].as<double>();
  if (capture && capture["maximum_stream_gap_ms"])
    cfg.maximum_stream_gap_ms = capture["maximum_stream_gap_ms"].as<double>();
  if (capture && capture["minimum_stable_duration_ms"])
    cfg.stable_duration_ms = capture["minimum_stable_duration_ms"].as<double>();
  if (cfg.baud_rate <= 0 || cfg.maximum_pose_age_ms <= 0 ||
      cfg.maximum_stream_gap_ms <= cfg.maximum_pose_age_ms || cfg.stable_duration_ms <= 0)
    throw std::runtime_error("invalid serial/timing configuration");
  cfg.attitude = calibration::load_attitude_convention(path);
  return cfg;
}

std::vector<cv::Point3f> make_board_points(const CameraConfig & cfg)
{
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<std::size_t>(cfg.cols * cfg.rows));
  for (int row = 0; row < cfg.rows; ++row) {
    for (int col = 0; col < cfg.cols; ++col) {
      points.emplace_back(static_cast<float>(col * cfg.spacing_mm),
                          static_cast<float>(row * cfg.spacing_mm), 0.0F);
    }
  }
  return points;
}

double rms_error(const std::vector<cv::Point2f> & measured,
                 const std::vector<cv::Point2f> & projected)
{
  if (measured.size() != projected.size() || measured.empty())
    return std::numeric_limits<double>::infinity();
  double sum = 0.0;
  for (std::size_t i = 0; i < measured.size(); ++i) {
    const auto difference = measured[i] - projected[i];
    sum += static_cast<double>(difference.x) * difference.x +
           static_cast<double>(difference.y) * difference.y;
  }
  return std::sqrt(sum / static_cast<double>(measured.size()));
}

// Force a consistent corner labeling across frames: the first corner must be the one
// closer to the image top-left. Detectors (SB vs classic) may otherwise return the
// grid rotated by 180 deg, which would make the fixed-board pose jump between frames.
void canonicalize_grid_order(std::vector<cv::Point2f> & pts)
{
  if (pts.size() < 2) return;
  const cv::Point2f & a = pts.front();
  const cv::Point2f & b = pts.back();
  if (a.x + a.y > b.x + b.y) std::reverse(pts.begin(), pts.end());
}

// cornerSubPix half window adapted to the observed square size, so the search window
// never reaches neighbouring corners when the board is far away.
int subpix_half_window(const std::vector<cv::Point2f> & pts, int cols, int rows)
{
  if (static_cast<int>(pts.size()) != cols * rows) return 5;
  std::vector<float> d;
  d.reserve(static_cast<std::size_t>(2 * cols * rows));
  for (int r = 0; r < rows; ++r)
    for (int c = 0; c + 1 < cols; ++c)
      d.push_back(static_cast<float>(cv::norm(pts[r * cols + c + 1] - pts[r * cols + c])));
  for (int r = 0; r + 1 < rows; ++r)
    for (int c = 0; c < cols; ++c)
      d.push_back(static_cast<float>(cv::norm(pts[(r + 1) * cols + c] - pts[r * cols + c])));
  if (d.empty()) return 5;
  std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
  const int w = static_cast<int>(std::lround(d[d.size() / 2] * 0.35));
  return std::clamp(w, 3, 11);
}

bool detect_checkerboard_scaled(const cv::Mat & gray, const cv::Size & pattern_size,
                                int target_width, bool use_sb, int flags,
                                std::vector<cv::Point2f> & out_points)
{
  const double scale =
    (gray.cols > target_width) ? (static_cast<double>(target_width) / gray.cols) : 1.0;
  cv::Mat detect_img;
  if (scale < 1.0) cv::resize(gray, detect_img, cv::Size(), scale, scale, cv::INTER_AREA);
  else detect_img = gray;

  out_points.clear();
  bool found = false;
  if (use_sb) {
    found = cv::findChessboardCornersSB(detect_img, pattern_size, out_points, flags);
  } else {
    found = cv::findChessboardCorners(detect_img, pattern_size, out_points, flags);
  }
  if (found && scale < 1.0) {
    const float inv = static_cast<float>(1.0 / scale);
    for (auto & pt : out_points) pt *= inv;
  }
  return found;
}

bool observe_board(const cv::Mat & image, const CameraConfig & cfg,
                   const std::vector<cv::Point3f> & board_points,
                   BoardObservation & result, bool precise)
{
  result = BoardObservation{};
  if (image.empty()) return false;

  cv::Mat gray;
  if (image.channels() == 1) gray = image;
  else cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

  const cv::Size pattern_size(cfg.cols, cfg.rows);
  bool found = false;

  if (cfg.board_type == "symmetric_circles") {
    const double scale = (gray.cols > 960) ? (960.0 / gray.cols) : 1.0;
    cv::Mat detect_img;
    if (scale < 1.0) cv::resize(gray, detect_img, cv::Size(), scale, scale, cv::INTER_AREA);
    else detect_img = gray;
    found = cv::findCirclesGrid(
      detect_img, pattern_size, result.image_points,
      cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING);
    if (found && scale < 1.0) {
      const float inv = static_cast<float>(1.0 / scale);
      for (auto & pt : result.image_points) pt *= inv;
    }
  } else if (cfg.board_type == "checkerboard") {
    // Use sector-based findChessboardCornersSB on downscaled gray:
    // deterministic O(W*H) runtime (~15-35 ms on 640px), never stalls in cvFindNextContour.
    found = detect_checkerboard_scaled(
      gray, pattern_size, 640, true, cv::CALIB_CB_NORMALIZE_IMAGE, result.image_points);
    if (!found && precise) {
      found = detect_checkerboard_scaled(
        gray, pattern_size, 960, true,
        cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_ACCURACY, result.image_points);
    }
    if (!found && precise) {
      found = detect_checkerboard_scaled(
        gray, pattern_size, 960, false,
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK,
        result.image_points);
    }
    if (found && precise) {
      const int w = subpix_half_window(result.image_points, cfg.cols, cfg.rows);
      cv::cornerSubPix(
        gray, result.image_points, cv::Size(w, w), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 30, 0.005));
    }
  } else {
    throw std::runtime_error("board_type must be symmetric_circles or checkerboard");
  }

  if (!found) return false;
  canonicalize_grid_order(result.image_points);

  cv::Mat rvec;
  cv::Mat tvec;
  if (!cv::solvePnP(board_points, result.image_points, cfg.camera_matrix, cfg.distortion,
                    rvec, tvec, false, cv::SOLVEPNP_IPPE)) {
    result.image_points.clear();
    return false;
  }
  cv::Mat tvec64;
  tvec.convertTo(tvec64, CV_64F);
  tvec64 = tvec64.reshape(1, 3);
  if (tvec64.at<double>(2) <= 0.0) {
    result.image_points.clear();
    return false;
  }
  std::vector<cv::Point2f> projected;
  cv::projectPoints(board_points, rvec, tvec64, cfg.camera_matrix, cfg.distortion, projected);
  result.reprojection_rms = rms_error(result.image_points, projected);
  result.found = std::isfinite(result.reprojection_rms);
  return result.found;
}

int next_index(const fs::path & folder)
{
  int index = 1;
  while (fs::exists(folder / (std::to_string(index) + ".jpg")) ||
         fs::exists(folder / (std::to_string(index) + ".txt"))) ++index;
  return index;
}

void write_pose_json(const fs::path & path, const PoseSample & pose, bool convention_verified,
                     Clock::time_point image_time, double pose_dt_ms, double pnp_rms,
                     double motion_deg)
{
  std::ofstream output(path);
  if (!output) throw std::runtime_error("cannot write " + path.string());
  const auto received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             pose.received_at.time_since_epoch())
                             .count();
  auto record = calibration::pose_record(pose.raw, pose.receive_index, received_ns,
                                         convention_verified);
  record["image_steady_timestamp_ns"] =
    std::chrono::duration_cast<std::chrono::nanoseconds>(image_time.time_since_epoch()).count();
  record["image_minus_pose_ms"] = pose_dt_ms;
  record["pnp_rms_px"] = pnp_rms;
  record["stationary_motion_deg"] = motion_deg;
  output << record.dump(2) << '\n';
}

void write_quaternion(const fs::path & path, const Eigen::Quaterniond & q)
{
  std::ofstream output(path);
  if (!output) throw std::runtime_error("cannot write " + path.string());
  output << std::fixed << std::setprecision(12)
         << q.w() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << '\n';
}

void write_manifest_header(const fs::path & path, bool clear)
{
  if (!clear && fs::exists(path) && fs::file_size(path) > 0) return;
  std::ofstream output(path, std::ios::trunc);
  if (!output) throw std::runtime_error("cannot write " + path.string());
  output << "id,received_steady_timestamp_ns,sample_time_ms,received_index,"
            "yaw_rad,pitch_rad,q_w,q_x,q_y,q_z,pnp_rms_px\n";
}

void append_manifest(const fs::path & path, int id, const PoseSample & pose, double pnp_rms)
{
  std::ofstream output(path, std::ios::app);
  if (!output) throw std::runtime_error("cannot append " + path.string());
  const auto received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             pose.received_at.time_since_epoch())
                             .count();
  const auto sp = calibration::mcu_pose_to_sp(pose.raw);
  output << id << ',' << received_ns << ',' << pose.raw.sample_time_ms << ','
         << pose.receive_index << ','
         << std::setprecision(12) << sp.yaw_rad << ',' << sp.pitch_rad << ','
         << pose.q.w() << ',' << pose.q.x() << ',' << pose.q.y() << ',' << pose.q.z() << ','
         << std::setprecision(6) << pnp_rms << '\n';
}


}  // namespace

int main(int argc, char ** argv)
{
  const std::string keys =
    "{help h ? | | show help}"
    "{camera-config c | configs/calibration.yaml | camera and board config}"
    "{session-config s | configs/calibration_session.yaml | protocol and attitude config}"
    "{output-folder o | assets/handeye_5a02 | output folder}"
    "{clear | | obsolete; use a new empty output folder}"
    "{pnp-limit | 1.5 | maximum PnP RMS in pixels}"
    "{min-angle | 3.0 | minimum rotation between saved samples in degrees}"
    "{min-interval-ms | 150 | minimum interval between saved samples}"
    "{still-deg | 0.15 | maximum gimbal rotation inside the stillness window in degrees}"
    "{still-ms | 0 | override configured stability duration; 0 uses session config}";
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  try {
    if (!cli.check()) {
      cli.printErrors();
      return 2;
    }
    const std::string camera_config_path = cli.get<std::string>("camera-config");
    const std::string session_config_path = cli.get<std::string>("session-config");
    const SessionConfig session = load_session_config(session_config_path);
    const CameraConfig camera_config = load_camera_config(camera_config_path);
    const auto board_points = make_board_points(camera_config);
    const double pnp_limit = cli.get<double>("pnp-limit");
    const double min_angle = cli.get<double>("min-angle");
    const auto min_interval = std::chrono::milliseconds(cli.get<int>("min-interval-ms"));
    const double still_deg = cli.get<double>("still-deg");
    const double requested_still_ms = cli.get<double>("still-ms");
    const double still_ms = requested_still_ms == 0 ? session.stable_duration_ms : requested_still_ms;
    if (still_deg <= 0.0 || still_ms <= 0.0)
      throw std::runtime_error("invalid stillness thresholds");
    // `clear` is a flag. Reading it with get<bool>() makes some OpenCV
    // versions expose the literal value "true" as a positional file path.
    const bool clear = cli.has("clear");
    if (pnp_limit <= 0.0 || min_angle < 0.0 || min_interval.count() < 0)
      throw std::runtime_error("invalid capture thresholds");

    const fs::path output_folder = cli.get<std::string>("output-folder");
    fs::create_directories(output_folder);
    if (clear) throw std::runtime_error("--clear is disabled; choose a new empty session folder");
    if (!fs::is_empty(output_folder))
      throw std::runtime_error("output folder is not empty; choose a new folder to avoid mixing sessions");
    const fs::path manifest_path = output_folder / "manifest.csv";
    write_manifest_header(manifest_path, true);
    fs::copy_file(camera_config_path, output_folder / "camera_config.yaml");
    fs::copy_file(session_config_path, output_folder / "session_config.yaml");
    {
      std::ofstream metadata(output_folder / "dataset.json");
      metadata << nlohmann::json{{"schema_version", 2}, {"protocol", "sentry_5a02"},
        {"attitude_source", "quaternion_wxyz"}, {"still_ms", still_ms},
        {"still_deg", still_deg}, {"maximum_pose_age_ms", session.maximum_pose_age_ms},
        {"pnp_limit_px", pnp_limit}, {"minimum_angle_deg", min_angle},
        {"minimum_interval_ms", min_interval.count()}}.dump(2) << '\n';
    }

    serial::Serial serial_port;
    serial_port.setPort(session.port);
    serial_port.setBaudrate(static_cast<uint32_t>(session.baud_rate));
    auto timeout = serial::Timeout::simpleTimeout(10);
    serial_port.setTimeout(timeout);
    serial_port.open();
    if (!serial_port.isOpen()) throw std::runtime_error("cannot open pose serial port");
    serial_port.setDTR(true);
    serial_port.setRTS(true);

    io::Camera camera(camera_config_path);
    calibration::ImuPoseParser parser;
    calibration::PoseStreamGuard stream_guard(session.maximum_stream_gap_ms);
    PoseBuffer pose_buffer;
    std::atomic<bool> stop_flag{false};
    std::atomic<bool> stream_lost{false};

    // Dedicated serial RX thread: continuously reads 5A02 with accurate arrival timestamps.
    std::thread serial_thread([&]() {
      std::vector<std::uint8_t> rx_buf;
      std::vector<calibration::ImuPose> poses;
      rx_buf.reserve(256);
      auto last_err_log = Clock::time_point{};

      while (!stop_flag.load(std::memory_order_relaxed)) {
        try {
          rx_buf.clear();
          const std::size_t avail = serial_port.available();
          if (avail > 0) {
            serial_port.read(rx_buf, std::min<std::size_t>(avail, 256));
          } else {
            // Blocks cleanly up to 10 ms in kernel select() without busy-spinning.
            serial_port.read(rx_buf, 1);
            if (!rx_buf.empty()) {
              const std::size_t more = serial_port.available();
              if (more > 0) {
                std::vector<std::uint8_t> tail;
                serial_port.read(tail, std::min<std::size_t>(more, 255));
                rx_buf.insert(rx_buf.end(), tail.begin(), tail.end());
              }
            }
          }
          if (rx_buf.empty()) continue;

          const auto rx_time = Clock::now();
          poses.clear();
          parser.push(rx_buf, poses);
          for (const auto & pose : poses) {
            const auto result = stream_guard.observe(pose.sample_time_ms, rx_time);
            if (result == calibration::PoseStreamGuard::Result::reference_lost) {
              stream_lost = true;
              pose_buffer.clear_on_reset();
              continue;
            }
            if (result == calibration::PoseStreamGuard::Result::duplicate) continue;
            PoseSample sample;
            sample.raw = pose;
            // Convert once at the serial receive boundary (MCU FRD -> SP FLU).
            sample.q = calibration::pose_quaternion(calibration::mcu_pose_to_sp(pose));
            sample.received_at = rx_time;
            sample.receive_index = stream_guard.receive_index();
            pose_buffer.push(sample, true);
          }
        } catch (const std::exception & e) {
          stream_guard.invalidate();
          stream_lost = true;
          pose_buffer.clear_on_reset();
          const auto now = Clock::now();
          if (std::chrono::duration<double>(now - last_err_log).count() >= 1.0) {
            std::cerr << "[WARN] 5A02 serial read error: " << e.what() << '\n';
            last_err_log = now;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
      }
    });

    // Dedicated asynchronous checkerboard preview thread: never blocks GUI / camera / serial.
    std::mutex detect_mutex;
    std::condition_variable detect_cv;
    cv::Mat pending_frame;
    bool has_pending_frame = false;

    std::mutex preview_mutex;
    PreviewState shared_preview;

    std::thread detect_thread([&]() {
      while (true) {
        cv::Mat work_img;
        {
          std::unique_lock<std::mutex> lock(detect_mutex);
          detect_cv.wait(lock, [&]() {
            return has_pending_frame || stop_flag.load(std::memory_order_relaxed);
          });
          if (stop_flag.load(std::memory_order_relaxed)) break;
          work_img = pending_frame;
          has_pending_frame = false;
        }

        const auto t0 = Clock::now();
        BoardObservation obs;
        const bool ok = observe_board(work_img, camera_config, board_points, obs, /*precise=*/false);
        const auto t1 = Clock::now();
        const double det_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

        std::lock_guard<std::mutex> lock(preview_mutex);
        shared_preview.found = ok;
        shared_preview.reprojection_rms = obs.reprojection_rms;
        shared_preview.detect_ms = det_ms;
        shared_preview.image_points = std::move(obs.image_points);
        shared_preview.updated_at = t1;
      }
    });

    struct ThreadCleanup {
      std::atomic<bool> & stop;
      std::condition_variable & cv;
      std::thread & t1;
      std::thread & t2;
      ~ThreadCleanup()
      {
        stop.store(true, std::memory_order_relaxed);
        cv.notify_all();
        if (t1.joinable()) t1.join();
        if (t2.joinable()) t2.join();
      }
    } thread_cleanup{stop_flag, detect_cv, detect_thread, serial_thread};

    Eigen::Quaterniond last_saved_q = Eigen::Quaterniond::Identity();
    bool have_saved_q = false;
    Clock::time_point last_saved_at = Clock::now();
    int index = 1;
    int saved_count = 0;
    Clock::time_point frame_timestamp;
    cv::Mat image;
    cv::Mat display;

    bool logged_frame_size = false;
    Clock::time_point prev_loop_t = Clock::now();
    double fps_ema = 0.0;
    std::string flash_msg;
    cv::Scalar flash_color(0, 255, 0);
    Clock::time_point flash_until{};

    std::cout << "[INFO] board " << camera_config.board_type << ' '
              << camera_config.cols << 'x' << camera_config.rows << "\n";
    if (camera_config.board_type == "symmetric_circles") {
      std::cout << "[WARN] symmetric circle grid has a 180-degree orientation ambiguity; "
                   "use an asymmetric board or orientation mark for final calibration\n";
    }
    std::cout << "[INFO] 5A02 capture on " << session.port << ", attitude verified="
              << (session.attitude.verified ? "true" : "false") << '\n';
    std::cout << "[INFO] async preview + serial thread enabled; stillness gate " << still_deg
              << " deg / " << still_ms << " ms; press s to save (hold the gimbal still), q/ESC to quit\n";

    while (true) {
      camera.read(image, frame_timestamp);
      if (image.empty()) continue;

      if (!logged_frame_size) {
        std::cout << "[INFO] actual camera frame: " << image.cols << "x" << image.rows << '\n';
        if (image.cols != camera_config.width || image.rows != camera_config.height)
          throw std::runtime_error("frame size differs from configured intrinsics");
        std::ofstream actual(output_folder / "actual_image.yaml");
        const auto info = camera.info();
        actual << "width: " << info.width << "\nheight: " << info.height
               << "\noffset_x: " << info.offset_x << "\noffset_y: " << info.offset_y
               << "\nrotation_deg: " << info.rotation_deg << "\n";
        logged_frame_size = true;
      }

      const auto now = Clock::now();
      const double loop_dt = std::chrono::duration<double>(now - prev_loop_t).count();
      prev_loop_t = now;
      if (loop_dt > 1e-4 && loop_dt < 2.0) {
        const double inst_fps = 1.0 / loop_dt;
        fps_ema = (fps_ema <= 0.0) ? inst_fps : (0.85 * fps_ema + 0.15 * inst_fps);
      }

      // Hand latest frame (zero-copy ref-count bump) to background detector if idle.
      {
        std::unique_lock<std::mutex> lock(detect_mutex, std::try_to_lock);
        if (lock.owns_lock()) {
          pending_frame = image;
          has_pending_frame = true;
          detect_cv.notify_one();
        }
      }

      // Snapshot latest preview result & latest 5A02 pose (non-blocking).
      PreviewState preview;
      {
        std::lock_guard<std::mutex> lock(preview_mutex);
        preview = shared_preview;
      }
      PoseSample latest_pose;
      const bool have_pose = pose_buffer.get_latest(latest_pose);
      const double pose_age_ms = have_pose
        ? std::chrono::duration<double, std::milli>(now - latest_pose.received_at).count()
        : std::numeric_limits<double>::infinity();
      const bool pose_fresh = have_pose && pose_age_ms <= session.maximum_pose_age_ms;
      double motion_deg = 0.0;
      int motion_samples = 0;
      bool window_covered = false;
      pose_buffer.motion_within(frame_timestamp, still_ms, motion_deg, motion_samples, window_covered);
      const bool is_still = pose_fresh && window_covered && motion_samples >= 3 &&
                            motion_deg <= still_deg && !stream_lost;

      // Resize directly into half-res display buffer (4x fewer pixels to draw on).
      constexpr float kDisplayScale = 0.5F;
      cv::resize(image, display, cv::Size(), kDisplayScale, kDisplayScale, cv::INTER_LINEAR);

      const bool preview_valid = preview.found &&
        std::chrono::duration<double, std::milli>(now - preview.updated_at).count() <= 600.0;
      if (preview_valid && !preview.image_points.empty()) {
        std::vector<cv::Point2f> scaled_pts(preview.image_points.size());
        for (std::size_t i = 0; i < preview.image_points.size(); ++i) {
          scaled_pts[i] = preview.image_points[i] * kDisplayScale;
        }
        cv::drawChessboardCorners(display, cv::Size(camera_config.cols, camera_config.rows),
                                  scaled_pts, true);
      }

      char line_buf[160];
      if (preview_valid) {
        std::snprintf(line_buf, sizeof(line_buf),
                      "BOARD FOUND (RMS=%.2fpx) | FPS=%.1f | det=%.0fms",
                      preview.reprojection_rms, fps_ema, preview.detect_ms);
      } else {
        std::snprintf(line_buf, sizeof(line_buf),
                      "board not found | FPS=%.1f | det=%.0fms",
                      fps_ema, preview.detect_ms);
      }
      cv::putText(display, line_buf, {12, 26}, cv::FONT_HERSHEY_SIMPLEX, 0.58,
                  preview_valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);

      if (pose_fresh) {
        std::snprintf(line_buf, sizeof(line_buf), "5A02 POSE OK  mcu=%u ms  age=%.0fms",
                      latest_pose.raw.sample_time_ms, pose_age_ms);
      } else if (have_pose) {
        std::snprintf(line_buf, sizeof(line_buf), "5A02 POSE STALE  mcu=%u ms  age=%.0fms",
                      latest_pose.raw.sample_time_ms, pose_age_ms);
      } else {
        std::snprintf(line_buf, sizeof(line_buf), "5A02 POSE MISSING (check USB / port / firmware)");
      }
      cv::putText(display, line_buf, {12, 52}, cv::FONT_HERSHEY_SIMPLEX, 0.56,
                  pose_fresh ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);

      if (stream_lost) {
        cv::putText(display, "REFERENCE LOST: quit and use a NEW session folder", {12, 210},
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0,0,255), 2);
      }
      if (have_pose) {
        const auto ypr = calibration::display_ypr(latest_pose.q);
        const auto sp = calibration::mcu_pose_to_sp(latest_pose.raw);
        std::snprintf(line_buf, sizeof(line_buf),
                      "YPR(deg): Y=%+.2f  P=%+.2f  R=%+.2f",
                      sp.yaw_rad * kRadToDeg,
                      sp.pitch_rad * kRadToDeg,
                      ypr[2] * kRadToDeg);
        cv::putText(display, line_buf, {12, 78}, cv::FONT_HERSHEY_SIMPLEX, 0.56,
                    cv::Scalar(255, 255, 255), 2);
      }

      if (motion_samples >= 3) {
        std::snprintf(line_buf, sizeof(line_buf), "%s  motion=%.3fdeg / %.0fms (n=%d)",
                      is_still ? "STILL" : "MOVING", motion_deg, still_ms, motion_samples);
      } else {
        std::snprintf(line_buf, sizeof(line_buf), "STILL CHECK: not enough 5A02 samples (n=%d)",
                      motion_samples);
      }
      cv::putText(display, line_buf, {12, 104}, cv::FONT_HERSHEY_SIMPLEX, 0.56,
                  is_still ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 2);

      cv::putText(display,
                  session.attitude.verified ? "ATTITUDE VERIFIED" : "ATTITUDE UNVERIFIED",
                  {12, 130}, cv::FONT_HERSHEY_SIMPLEX, 0.56,
                  session.attitude.verified ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 165, 255), 2);

      std::snprintf(line_buf, sizeof(line_buf), "saved: %d   [s]=save   [q/ESC]=quit", saved_count);
      cv::putText(display, line_buf, {12, 156}, cv::FONT_HERSHEY_SIMPLEX, 0.58,
                  cv::Scalar(0, 255, 255), 2);

      if (now < flash_until && !flash_msg.empty()) {
        cv::putText(display, flash_msg, {12, 188}, cv::FONT_HERSHEY_SIMPLEX, 0.65, flash_color, 2);
      }

      cv::imshow("capture_handeye", display);
      const int key = cv::waitKey(1) & 0xff;
      if (key == 'q' || key == 27) break;
      if (key != 's') continue;

      // Save path: nearest 5A02 sample to the frame timestamp + full-res subpixel corners.
      PoseSample matched_pose;
      double pose_dt_ms = std::numeric_limits<double>::infinity();
      const bool matched_pose_ok = pose_buffer.lookup_nearest(
        frame_timestamp, session.maximum_pose_age_ms, matched_pose, pose_dt_ms);
      const bool still_ok = is_still && !stream_lost;

      BoardObservation board;
      const bool board_ok = observe_board(image, camera_config, board_points, board, /*precise=*/true);
      const bool interval_ok = !have_saved_q || (now - last_saved_at >= min_interval);
      const double delta_angle_deg = (!have_saved_q || !matched_pose_ok)
        ? std::numeric_limits<double>::infinity()
        : 2.0 * std::acos(std::clamp(std::abs(last_saved_q.dot(matched_pose.q)), 0.0, 1.0)) *
            kRadToDeg;
      const bool angle_ok = !have_saved_q || delta_angle_deg >= min_angle;

      if (!board_ok || board.reprojection_rms > pnp_limit || !matched_pose_ok ||
          !still_ok || !interval_ok || !angle_ok) {
        std::cout << "[REJECT] board=" << board_ok << " pnp=" << board.reprojection_rms
                  << " pose=" << matched_pose_ok << " pose_dt_ms=" << pose_dt_ms
                  << " still=" << still_ok << " (motion=" << motion_deg << "deg n="
                  << motion_samples << ")"
                  << " interval=" << interval_ok << " angle=" << angle_ok
                  << " (d_deg=" << delta_angle_deg << ")\n";
        if (!still_ok) {
          std::snprintf(line_buf, sizeof(line_buf),
                        "REJECT: NOT STILL (motion=%.3fdeg) - hold still and retry", motion_deg);
        } else {
          std::snprintf(line_buf, sizeof(line_buf),
                        "REJECT: board=%d pnp=%.2f pose=%d angle=%d",
                        board_ok ? 1 : 0, board.reprojection_rms,
                        matched_pose_ok ? 1 : 0, angle_ok ? 1 : 0);
        }
        flash_msg = line_buf;
        flash_color = cv::Scalar(0, 0, 255);
        flash_until = Clock::now() + std::chrono::milliseconds(1200);
        continue;
      }

      const auto image_path = output_folder / (std::to_string(index) + ".jpg");
      const auto q_path = output_folder / (std::to_string(index) + ".txt");
      const auto pose_path = output_folder / (std::to_string(index) + ".pose.json");
      if (!cv::imwrite(image_path.string(), image)) throw std::runtime_error("image write failed");
      if (stream_lost) throw std::runtime_error("reference lost during save; start a new session");
      write_quaternion(q_path, matched_pose.q);
      write_pose_json(pose_path, matched_pose, session.attitude.verified, frame_timestamp,
                      pose_dt_ms, board.reprojection_rms, motion_deg);
      append_manifest(manifest_path, index, matched_pose, board.reprojection_rms);
      last_saved_q = matched_pose.q;
      last_saved_at = now;
      have_saved_q = true;
      ++index;
      ++saved_count;
      std::cout << "[SAVE] " << image_path << " pnp_rms=" << std::fixed << std::setprecision(3)
                << board.reprojection_rms << "px pose_dt=" << std::setprecision(1) << pose_dt_ms
                << "ms motion=" << std::setprecision(3) << motion_deg << "deg\n";
      std::snprintf(line_buf, sizeof(line_buf), "SAVED #%d (RMS=%.2fpx, dt=%.0fms)",
                    saved_count, board.reprojection_rms, pose_dt_ms);
      flash_msg = line_buf;
      flash_color = cv::Scalar(0, 255, 0);
      flash_until = Clock::now() + std::chrono::milliseconds(1000);
    }

    stop_flag.store(true, std::memory_order_relaxed);
    detect_cv.notify_all();
    if (detect_thread.joinable()) detect_thread.join();
    if (serial_thread.joinable()) serial_thread.join();

    const auto & stats = parser.stats();
    std::ofstream summary(output_folder / "capture_summary.json");
    summary << nlohmann::json{{"saved_samples",saved_count}, {"frames_ok",stats.frames_ok},
      {"bytes_seen",stats.bytes_seen}, {"other_frames",stats.other_frames},
      {"bad_crc8",stats.bad_crc8}, {"bad_crc16",stats.bad_crc16},
      {"invalid_length",stats.invalid_length}, {"invalid_payload",stats.invalid_payload},
      {"reference_lost",stream_lost.load()}}.dump(2) << '\n';
    std::cout << "[INFO] saved=" << saved_count << " frames_ok=" << stats.frames_ok
              << " crc8_errors=" << stats.bad_crc8
              << " crc16_errors=" << stats.bad_crc16
              << " reference_lost=" << stream_lost.load()
              << " bytes=" << stats.bytes_seen
              << " other_frames=" << stats.other_frames
              << " bad_len=" << stats.invalid_length
              << " bad_payload=" << stats.invalid_payload << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "[FAIL] " << error.what() << '\n';
    return 2;
  }
}
