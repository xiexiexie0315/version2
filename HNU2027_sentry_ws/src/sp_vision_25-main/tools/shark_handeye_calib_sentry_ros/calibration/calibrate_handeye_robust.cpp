#include "attitude_convention.hpp"
#include "pose_record.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

struct Config {
  int cols = 0;
  int rows = 0;
  double spacing_mm = 0.0;
  std::string board_type = "symmetric_circles";
  cv::Mat camera_matrix;
  cv::Mat distortion;
  Eigen::Matrix3d R_gimbal2imubody = Eigen::Matrix3d::Identity();
};

struct Sample {
  int id = 0;
  std::vector<cv::Point2f> image_points;
  cv::Mat R_board2camera;
  cv::Mat t_board2camera;
  Eigen::Matrix3d R_gimbal2world = Eigen::Matrix3d::Identity();
  double pnp_rms_px = 0.0;
};

struct Pose {
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d t = Eigen::Vector3d::Zero();  // millimetres
};

struct Candidate {
  std::string method;
  Pose camera2gimbal;
  Pose board2world;
  std::vector<double> frame_rms;
  double median_rms = std::numeric_limits<double>::infinity();
  double p95_rms = std::numeric_limits<double>::infinity();
  double mean_rms = std::numeric_limits<double>::infinity();
  bool valid = false;
};

struct Intrinsics {
  double fx = 0, fy = 0, cx = 0, cy = 0;
  double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;
};

struct BootstrapStats {
  int runs = 0;
  Eigen::Vector3d t_std_mm = Eigen::Vector3d::Zero();
  double rot_rms_deg = 0.0;
};

// ---------------------------------------------------------------- helpers

std::string timestamp_now()
{
  const std::time_t t = std::time(nullptr);
  std::tm tm = *std::localtime(&t);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", &tm);
  return buf;
}

double rms_error(const std::vector<cv::Point2f> & a, const std::vector<cv::Point2f> & b)
{
  if (a.size() != b.size() || a.empty()) return std::numeric_limits<double>::infinity();
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    const cv::Point2f d = a[i] - b[i];
    sum += static_cast<double>(d.x) * d.x + static_cast<double>(d.y) * d.y;
  }
  return std::sqrt(sum / static_cast<double>(a.size()));
}

std::vector<cv::Point3f> make_board_points(const Config & cfg)
{
  std::vector<cv::Point3f> points;
  points.reserve(static_cast<std::size_t>(cfg.cols * cfg.rows));
  for (int r = 0; r < cfg.rows; ++r)
    for (int c = 0; c < cfg.cols; ++c)
      points.emplace_back(static_cast<float>(c * cfg.spacing_mm),
                          static_cast<float>(r * cfg.spacing_mm), 0.0F);
  return points;
}

Config load_config(const std::string & path)
{
  const YAML::Node yaml = YAML::LoadFile(path);
  Config cfg;
  cfg.cols = yaml["pattern_cols"].as<int>();
  cfg.rows = yaml["pattern_rows"].as<int>();
  cfg.spacing_mm = yaml["center_distance_mm"].as<double>();
  if (yaml["board_type"] && yaml["board_type"].IsScalar())
    cfg.board_type = yaml["board_type"].as<std::string>();
  cfg.camera_matrix = cv::Mat(3, 3, CV_64F);
  const auto camera_data = yaml["camera_matrix"].as<std::vector<double>>();
  if (camera_data.size() != 9) throw std::runtime_error("camera_matrix must contain 9 values");
  std::copy(camera_data.begin(), camera_data.end(), cfg.camera_matrix.ptr<double>());
  const auto distortion_data = yaml["distort_coeffs"].as<std::vector<double>>();
  if (distortion_data.empty()) throw std::runtime_error("distort_coeffs is empty");
  cfg.distortion = cv::Mat(distortion_data).reshape(1, 1).clone();
  const auto R_data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  if (R_data.size() != 9) throw std::runtime_error("R_gimbal2imubody must contain 9 values");
  cfg.R_gimbal2imubody = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
    R_data.data());
  if (!cfg.R_gimbal2imubody.allFinite() || std::abs(cfg.R_gimbal2imubody.determinant() - 1.0) > 1e-3 ||
      (cfg.R_gimbal2imubody.transpose() * cfg.R_gimbal2imubody - Eigen::Matrix3d::Identity())
          .norm() > 1e-3)
    throw std::runtime_error("R_gimbal2imubody is not a valid rotation matrix");
  if (cfg.cols < 3 || cfg.rows < 3 || cfg.spacing_mm <= 0.0)
    throw std::runtime_error("invalid calibration board dimensions");
  if (cfg.board_type != "symmetric_circles" && cfg.board_type != "checkerboard")
    throw std::runtime_error("board_type must be symmetric_circles or checkerboard");
  return cfg;
}

bool quaternion_to_gimbal2world(const Eigen::Quaterniond & q_in,
                                const Eigen::Matrix3d & R_gimbal2imubody,
                                Eigen::Matrix3d & R_gimbal2world)
{
  if (!q_in.coeffs().array().isFinite().all()) return false;
  const double norm = q_in.norm();
  if (!std::isfinite(norm) || norm < 0.9 || norm > 1.1) return false;
  const Eigen::Matrix3d R_imu = q_in.normalized().toRotationMatrix();
  R_gimbal2world = R_gimbal2imubody.transpose() * R_imu * R_gimbal2imubody;
  return R_gimbal2world.array().isFinite().all();
}

bool read_quaternion_txt(const fs::path & path, Eigen::Quaterniond & q)
{
  std::ifstream input(path);
  double w = 0.0, x = 0.0, y = 0.0, z = 0.0;
  if (!(input >> w >> x >> y >> z)) return false;
  q = Eigen::Quaterniond(w, x, y, z);
  return true;
}

bool read_pose_json(const fs::path & path, const calibration::AttitudeConvention & convention,
                    Eigen::Quaterniond & q)
{
  std::ifstream input(path);
  if (!input) return false;
  const auto j = nlohmann::json::parse(input);
  if (j.contains("schema_version")) {
    if (convention.source != "quaternion_wxyz")
      throw std::runtime_error("new quaternion dataset requires attitude.source=quaternion_wxyz");
    q = calibration::quaternion_from_record(j);
  } else {
    if (convention.source != "euler_rad")
      throw std::runtime_error("legacy Euler dataset requires an explicit historical session config");
    q = calibration::euler_to_quaternion(j.at("yaw_rad").get<double>(),
      j.at("pitch_rad").get<double>(), j.at("roll_rad").get<double>(), convention);
  }
  return true;
}

void canonicalize_grid_order(std::vector<cv::Point2f> & pts)
{
  if (pts.size() < 2) return;
  const cv::Point2f & a = pts.front();
  const cv::Point2f & b = pts.back();
  if (a.x + a.y > b.x + b.y) std::reverse(pts.begin(), pts.end());
}

int subpix_half_window(const std::vector<cv::Point2f> & pts, int cols, int rows)
{
  if (static_cast<int>(pts.size()) != cols * rows) return 5;
  std::vector<float> d;
  for (int r = 0; r < rows; ++r)
    for (int c = 0; c + 1 < cols; ++c)
      d.push_back(static_cast<float>(cv::norm(pts[r * cols + c + 1] - pts[r * cols + c])));
  for (int r = 0; r + 1 < rows; ++r)
    for (int c = 0; c < cols; ++c)
      d.push_back(static_cast<float>(cv::norm(pts[(r + 1) * cols + c] - pts[r * cols + c])));
  if (d.empty()) return 5;
  std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
  return std::clamp(static_cast<int>(std::lround(d[d.size() / 2] * 0.35)), 3, 11);
}

bool solve_board_pose(const cv::Mat & image, const Config & cfg,
                      const std::vector<cv::Point3f> & board_points,
                      std::vector<cv::Point2f> & image_points,
                      cv::Mat & R_board2camera, cv::Mat & t_board2camera,
                      double & reprojection_rms)
{
  cv::Mat gray;
  if (image.channels() == 1) gray = image;
  else cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  const cv::Size pattern_size(cfg.cols, cfg.rows);
  bool found = false;
  if (cfg.board_type == "symmetric_circles") {
    found = cv::findCirclesGrid(gray, pattern_size, image_points,
                                cv::CALIB_CB_SYMMETRIC_GRID | cv::CALIB_CB_CLUSTERING);
  } else {
    const double scale = (gray.cols > 960) ? (960.0 / gray.cols) : 1.0;
    cv::Mat detect_img;
    if (scale < 1.0) cv::resize(gray, detect_img, cv::Size(), scale, scale, cv::INTER_AREA);
    else detect_img = gray;
    found = cv::findChessboardCornersSB(
      detect_img, pattern_size, image_points,
      cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_ACCURACY);
    if (!found) {
      found = cv::findChessboardCorners(
        detect_img, pattern_size, image_points,
        cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);
    }
    if (found) {
      if (scale < 1.0) {
        const float inv = static_cast<float>(1.0 / scale);
        for (auto & pt : image_points) pt *= inv;
      }
      const int w = subpix_half_window(image_points, cfg.cols, cfg.rows);
      cv::cornerSubPix(
        gray, image_points, cv::Size(w, w), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 30, 0.005));
    }
  }
  if (!found) return false;
  canonicalize_grid_order(image_points);

  std::vector<cv::Mat> rvec_candidates;
  std::vector<cv::Mat> tvec_candidates;
  const int solution_count = cv::solvePnPGeneric(
    board_points, image_points, cfg.camera_matrix, cfg.distortion,
    rvec_candidates, tvec_candidates, false, cv::SOLVEPNP_IPPE);
  if (solution_count <= 0 || rvec_candidates.size() != tvec_candidates.size()) return false;

  double best_error = std::numeric_limits<double>::infinity();
  int best_index = -1;
  for (std::size_t i = 0; i < rvec_candidates.size(); ++i) {
    cv::Mat rvec, tvec;
    rvec_candidates[i].convertTo(rvec, CV_64F);
    tvec_candidates[i].convertTo(tvec, CV_64F);
    tvec = tvec.reshape(1, 3).clone();
    if (tvec.total() != 3 || tvec.at<double>(2) <= 0.0) continue;
    std::vector<cv::Point2f> projected;
    cv::projectPoints(board_points, rvec, tvec, cfg.camera_matrix, cfg.distortion, projected);
    const double error = rms_error(image_points, projected);
    if (std::isfinite(error) && error < best_error) {
      best_error = error;
      best_index = static_cast<int>(i);
    }
  }
  if (best_index < 0) return false;

  cv::Mat rvec, tvec;
  rvec_candidates[best_index].convertTo(rvec, CV_64F);
  tvec_candidates[best_index].convertTo(tvec, CV_64F);
  cv::Rodrigues(rvec, R_board2camera);
  t_board2camera = tvec.reshape(1, 3).clone();
  reprojection_rms = best_error;
  return std::isfinite(reprojection_rms);
}

std::vector<fs::path> image_files(const fs::path & folder)
{
  std::map<int, fs::path> numbered;
  const std::regex name(R"(^([0-9]+)\.(jpg|jpeg|png)$)", std::regex::icase);
  for (const auto & entry : fs::directory_iterator(folder)) {
    if (!entry.is_regular_file()) continue;
    std::smatch match;
    const std::string filename = entry.path().filename().string();
    if (!std::regex_match(filename, match, name)) continue;
    numbered.emplace(std::stoi(match[1].str()), entry.path());
  }
  std::vector<fs::path> result;
  for (const auto & [id, path] : numbered) result.push_back(path);
  return result;
}

Eigen::Matrix3d mat_to_eigen(const cv::Mat & input)
{
  Eigen::Matrix3d result;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) result(r, c) = input.at<double>(r, c);
  return result;
}

cv::Mat eigen_to_mat(const Eigen::Matrix3d & input)
{
  cv::Mat result(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) result.at<double>(r, c) = input(r, c);
  return result;
}

Eigen::Vector3d vec_to_eigen(const cv::Mat & v)
{
  return Eigen::Vector3d(v.at<double>(0), v.at<double>(1), v.at<double>(2));
}

bool is_valid_rotation(const cv::Mat & rotation)
{
  if (rotation.rows != 3 || rotation.cols != 3 || rotation.type() != CV_64F) return false;
  const Eigen::Matrix3d r = mat_to_eigen(rotation);
  return r.array().isFinite().all() && std::abs(r.determinant() - 1.0) < 1e-3 &&
         (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() < 1e-3;
}

bool is_finite_vector(const cv::Mat & vector)
{
  if (vector.rows != 3 || vector.cols != 1 || vector.type() != CV_64F) return false;
  for (int i = 0; i < 3; ++i)
    if (!std::isfinite(vector.at<double>(i))) return false;
  return true;
}

double rotation_angle_deg(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  const double trace = std::clamp((a.transpose() * b).trace(), -1.0, 3.0);
  return std::acos(std::clamp((trace - 1.0) * 0.5, -1.0, 1.0)) * kRadToDeg;
}

Eigen::Quaterniond mean_rotation(const std::vector<Eigen::Matrix3d> & rotations)
{
  Eigen::Quaterniond mean(rotations.front());
  for (int iteration = 0; iteration < 30; ++iteration) {
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    for (const auto & rotation : rotations) {
      Eigen::Quaterniond error = mean.conjugate() * Eigen::Quaterniond(rotation);
      if (error.w() < 0.0) error.coeffs() *= -1.0;
      const Eigen::AngleAxisd aa(error);
      delta += aa.axis() * aa.angle();
    }
    delta /= static_cast<double>(rotations.size());
    if (delta.norm() < 1e-12) break;
    mean = (mean * Eigen::Quaterniond(Eigen::AngleAxisd(delta.norm(), delta.normalized())))
             .normalized();
  }
  return mean;
}

// Board pose in camera predicted from the hand-eye model. Same chain as the runtime solver:
// p_world = R_g2w * (R_c2g * p_cam + t_c2g).
void predict_board2camera(const Sample & s, const Pose & X, const Pose & B,
                          Eigen::Matrix3d & R_b2c, Eigen::Vector3d & t_b2c)
{
  const Eigen::Matrix3d Rt = X.R.transpose();
  R_b2c = Rt * s.R_gimbal2world.transpose() * B.R;
  t_b2c = Rt * (s.R_gimbal2world.transpose() * B.t - X.t);
}

void fill_stats(Candidate & c)
{
  if (c.frame_rms.empty()) return;
  c.mean_rms = std::accumulate(c.frame_rms.begin(), c.frame_rms.end(), 0.0) /
               static_cast<double>(c.frame_rms.size());
  std::vector<double> sorted = c.frame_rms;
  std::sort(sorted.begin(), sorted.end());
  c.median_rms = sorted[sorted.size() / 2];
  c.p95_rms = sorted[std::min(sorted.size() - 1,
                              static_cast<std::size_t>(std::ceil(0.95 * sorted.size()) - 1))];
  c.valid = std::isfinite(c.mean_rms);
}

// Fixed-board reprojection with an explicit board pose.
Candidate evaluate_fixed(const std::vector<Sample> & samples,
                         const std::vector<cv::Point3f> & board_points,
                         const cv::Mat & K, const cv::Mat & D,
                         const Pose & X, const Pose & B, const std::string & method)
{
  Candidate result;
  result.method = method;
  result.camera2gimbal = X;
  result.board2world = B;
  for (const auto & sample : samples) {
    Eigen::Matrix3d R_b2c;
    Eigen::Vector3d t_b2c;
    predict_board2camera(sample, X, B, R_b2c, t_b2c);
    cv::Mat rvec;
    cv::Rodrigues(eigen_to_mat(R_b2c), rvec);
    cv::Mat tvec = (cv::Mat_<double>(3, 1) << t_b2c(0), t_b2c(1), t_b2c(2));
    std::vector<cv::Point2f> projected;
    cv::projectPoints(board_points, rvec, tvec, K, D, projected);
    result.frame_rms.push_back(rms_error(sample.image_points, projected));
  }
  fill_stats(result);
  return result;
}

// Fixed-board reprojection where the board pose is the mean over all frames.
Candidate evaluate(const std::vector<Sample> & samples,
                   const std::vector<cv::Point3f> & board_points,
                   const cv::Mat & K, const cv::Mat & D,
                   const Pose & X, const std::string & method)
{
  std::vector<Eigen::Matrix3d> rotations;
  Eigen::Vector3d t_sum = Eigen::Vector3d::Zero();
  for (const auto & sample : samples) {
    const Eigen::Matrix3d R_b2c = mat_to_eigen(sample.R_board2camera);
    const Eigen::Vector3d t_b2c = vec_to_eigen(sample.t_board2camera);
    rotations.push_back(sample.R_gimbal2world * X.R * R_b2c);
    t_sum += sample.R_gimbal2world * (X.R * t_b2c + X.t);
  }
  Pose B;
  B.R = mean_rotation(rotations).toRotationMatrix();
  B.t = t_sum / static_cast<double>(samples.size());
  return evaluate_fixed(samples, board_points, K, D, X, B, method);
}

void check_excitation(const std::vector<Sample> & samples)
{
  if (samples.size() < 2) throw std::runtime_error("at least two valid samples are required");
  std::vector<double> angles;
  cv::Mat excitation;
  const Eigen::Matrix3d & reference = samples.front().R_gimbal2world;
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const Eigen::Matrix3d relative = reference.transpose() * samples[i].R_gimbal2world;
    angles.push_back(rotation_angle_deg(Eigen::Matrix3d::Identity(), relative));
    excitation.push_back(eigen_to_mat(Eigen::Matrix3d::Identity() - relative));
  }
  const double max_angle = *std::max_element(angles.begin(), angles.end());
  cv::SVD svd(excitation, cv::SVD::NO_UV);
  const double min_singular = svd.w.at<double>(2);
  std::cout << "[CHECK] max relative rotation: " << max_angle
            << " deg, min singular(I-R): " << min_singular << '\n';
  if (max_angle < 8.0 || min_singular < 1e-3)
    throw std::runtime_error("pose excitation is insufficient or single-axis degenerate");
}

// ---------------------------------------------------------------- hand-eye

Candidate solve_handeye_best(const std::vector<Sample> & samples,
                             const std::vector<cv::Point3f> & board_points,
                             const Config & cfg, bool verbose)
{
  // ANDREFF is intentionally excluded: its linear system has t_gimbal2world on the
  // right-hand side, which is identically zero for a gimbal that only rotates, so the
  // solution degenerates to R = 0 ("determinant(R) is null").
  const std::vector<std::pair<cv::HandEyeCalibrationMethod, std::string>> methods{
    {cv::CALIB_HAND_EYE_TSAI, "TSAI"},
    {cv::CALIB_HAND_EYE_PARK, "PARK"},
    {cv::CALIB_HAND_EYE_HORAUD, "HORAUD"},
    {cv::CALIB_HAND_EYE_DANIILIDIS, "DANIILIDIS"}};

  std::vector<cv::Mat> R_g2w, t_g2w, R_b2c, t_b2c;
  for (const auto & sample : samples) {
    R_g2w.push_back(eigen_to_mat(sample.R_gimbal2world));
    t_g2w.emplace_back(cv::Mat::zeros(3, 1, CV_64F));
    R_b2c.push_back(sample.R_board2camera);
    t_b2c.push_back(sample.t_board2camera);
  }
  Candidate best;
  for (const auto & [method, name] : methods) {
    cv::Mat R_c2g, t_c2g;
    try {
      cv::calibrateHandEye(R_g2w, t_g2w, R_b2c, t_b2c, R_c2g, t_c2g, method);
    } catch (const cv::Exception & e) {
      std::cerr << "[WARN] hand-eye " << name << " threw: " << e.msg << '\n';
      continue;
    }
    if (!is_valid_rotation(R_c2g) || !is_finite_vector(t_c2g)) {
      if (verbose) std::cerr << "[WARN] hand-eye " << name << " returned an invalid result\n";
      continue;
    }
    Pose X;
    X.R = mat_to_eigen(R_c2g);
    X.t = vec_to_eigen(t_c2g);
    Candidate candidate = evaluate(samples, board_points, cfg.camera_matrix, cfg.distortion, X, name);
    if (verbose) {
      std::cout << "  [" << std::setw(10) << name << "] median=" << std::fixed
                << std::setprecision(3) << candidate.median_rms << " px  p95=" << candidate.p95_rms
                << " px  t(mm)=[" << std::setprecision(2) << X.t.transpose() << "]\n";
    }
    if (candidate.valid && (!best.valid || candidate.median_rms < best.median_rms))
      best = std::move(candidate);
  }
  return best;
}

// ---------------------------------------------------------------- LM refinement

Intrinsics make_intrinsics(const cv::Mat & K, const cv::Mat & D)
{
  Intrinsics in;
  in.fx = K.at<double>(0, 0);
  in.fy = K.at<double>(1, 1);
  in.cx = K.at<double>(0, 2);
  in.cy = K.at<double>(1, 2);
  const cv::Mat d = D.reshape(1, 1);
  const auto get = [&](int i) { return static_cast<int>(d.total()) > i ? d.at<double>(i) : 0.0; };
  in.k1 = get(0);
  in.k2 = get(1);
  in.p1 = get(2);
  in.p2 = get(3);
  in.k3 = get(4);
  return in;
}

Eigen::Vector2d project(const Intrinsics & in, const Eigen::Vector3d & pc)
{
  const double x = pc.x() / pc.z();
  const double y = pc.y() / pc.z();
  const double r2 = x * x + y * y;
  const double radial = 1.0 + in.k1 * r2 + in.k2 * r2 * r2 + in.k3 * r2 * r2 * r2;
  const double xd = x * radial + 2.0 * in.p1 * x * y + in.p2 * (r2 + 2.0 * x * x);
  const double yd = y * radial + in.p1 * (r2 + 2.0 * y * y) + 2.0 * in.p2 * x * y;
  return {in.fx * xd + in.cx, in.fy * yd + in.cy};
}

Eigen::Matrix3d so3_exp(const Eigen::Vector3d & w)
{
  const double theta = w.norm();
  if (theta < 1e-12) {
    Eigen::Matrix3d S;
    S << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
    return Eigen::Matrix3d::Identity() + S;
  }
  return Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
}

// 12-dof increment: [dR_c2g(3) dt_c2g(3, mm) dR_b2w(3) dt_b2w(3, mm)], right-multiplied rotations.
void apply_delta(const Pose & X0, const Pose & B0, const Eigen::Matrix<double, 12, 1> & d,
                 Pose & X, Pose & B)
{
  X.R = X0.R * so3_exp(d.segment<3>(0));
  X.t = X0.t + d.segment<3>(3);
  B.R = B0.R * so3_exp(d.segment<3>(6));
  B.t = B0.t + d.segment<3>(9);
}

void compute_residuals(const std::vector<Sample> & samples,
                       const std::vector<Eigen::Vector3d> & P, const Intrinsics & in,
                       const Pose & X, const Pose & B, Eigen::VectorXd & r)
{
  r.resize(static_cast<Eigen::Index>(2 * samples.size() * P.size()));
  Eigen::Index idx = 0;
  for (const auto & s : samples) {
    Eigen::Matrix3d R_b2c;
    Eigen::Vector3d t_b2c;
    predict_board2camera(s, X, B, R_b2c, t_b2c);
    for (std::size_t k = 0; k < P.size(); ++k) {
      const Eigen::Vector3d pc = R_b2c * P[k] + t_b2c;
      if (pc.z() <= 1e-6) {
        r(idx++) = 1e3;
        r(idx++) = 1e3;
        continue;
      }
      const Eigen::Vector2d uv = project(in, pc);
      r(idx++) = uv.x() - s.image_points[k].x;
      r(idx++) = uv.y() - s.image_points[k].y;
    }
  }
}

// Huber cost per 2D corner residual; also returns IRLS weights.
double robust_cost(const Eigen::VectorXd & r, double delta, Eigen::VectorXd * weights)
{
  double cost = 0.0;
  if (weights) weights->resize(r.size());
  for (Eigen::Index i = 0; i + 1 < r.size(); i += 2) {
    const double e = std::hypot(r(i), r(i + 1));
    double w = 1.0;
    if (e <= delta) {
      cost += 0.5 * e * e;
    } else {
      cost += delta * (e - 0.5 * delta);
      w = delta / e;
    }
    if (weights) {
      (*weights)(i) = w;
      (*weights)(i + 1) = w;
    }
  }
  return cost;
}

bool refine_lm(const std::vector<Sample> & samples, const std::vector<Eigen::Vector3d> & P,
               const Intrinsics & in, Pose & X, Pose & B, int max_iterations,
               double huber_delta_px, int * iterations_out = nullptr)
{
  Eigen::VectorXd r;
  compute_residuals(samples, P, in, X, B, r);
  Eigen::VectorXd w;
  double cost = robust_cost(r, huber_delta_px, &w);
  double lambda = 1e-3;
  int iter = 0;
  bool converged = false;
  const double eps_rot = 1e-6;
  const double eps_trans = 1e-4;  // mm

  for (; iter < max_iterations; ++iter) {
    Eigen::MatrixXd J(r.size(), 12);
    for (int j = 0; j < 12; ++j) {
      Eigen::Matrix<double, 12, 1> d = Eigen::Matrix<double, 12, 1>::Zero();
      const double eps = ((j / 3) % 2 == 0) ? eps_rot : eps_trans;
      Pose Xp, Bp, Xm, Bm;
      Eigen::VectorXd rp, rm;
      d(j) = eps;
      apply_delta(X, B, d, Xp, Bp);
      compute_residuals(samples, P, in, Xp, Bp, rp);
      d(j) = -eps;
      apply_delta(X, B, d, Xm, Bm);
      compute_residuals(samples, P, in, Xm, Bm, rm);
      J.col(j) = (rp - rm) / (2.0 * eps);
    }
    const Eigen::MatrixXd WJ = w.asDiagonal() * J;
    const Eigen::Matrix<double, 12, 12> H = J.transpose() * WJ;
    const Eigen::Matrix<double, 12, 1> g = WJ.transpose() * r;

    bool accepted = false;
    Eigen::Matrix<double, 12, 1> dx = Eigen::Matrix<double, 12, 1>::Zero();
    for (int attempt = 0; attempt < 12; ++attempt) {
      Eigen::Matrix<double, 12, 12> A = H;
      A.diagonal() += lambda * H.diagonal().cwiseMax(1e-9);
      dx = A.ldlt().solve(-g);
      if (!dx.allFinite()) {
        lambda *= 10.0;
        continue;
      }
      Pose Xn, Bn;
      apply_delta(X, B, dx, Xn, Bn);
      Eigen::VectorXd rn;
      compute_residuals(samples, P, in, Xn, Bn, rn);
      Eigen::VectorXd wn;
      const double cost_new = robust_cost(rn, huber_delta_px, &wn);
      if (cost_new < cost) {
        const double rel = (cost - cost_new) / std::max(cost, 1e-12);
        X = Xn;
        B = Bn;
        r = rn;
        w = wn;
        cost = cost_new;
        lambda = std::max(lambda / 10.0, 1e-9);
        accepted = true;
        if (rel < 1e-10) converged = true;
        break;
      }
      lambda *= 10.0;
      if (lambda > 1e10) break;
    }
    if (!accepted) break;
    if (converged || dx.norm() < 1e-10) {
      ++iter;
      break;
    }
  }
  if (iterations_out) *iterations_out = iter;
  return X.R.allFinite() && X.t.allFinite() && B.R.allFinite() && B.t.allFinite();
}

BootstrapStats bootstrap(const std::vector<Sample> & samples, const std::vector<Eigen::Vector3d> & P,
                         const Intrinsics & in, const Pose & X_ref, const Pose & B_ref, int runs,
                         double huber_delta_px)
{
  BootstrapStats stats;
  if (runs <= 0 || samples.size() < 8) return stats;
  std::mt19937 rng(20261213);
  std::uniform_int_distribution<std::size_t> pick(0, samples.size() - 1);
  std::vector<Eigen::Vector3d> ts;
  double rot_sq = 0.0;
  for (int b = 0; b < runs; ++b) {
    std::vector<Sample> resampled;
    resampled.reserve(samples.size());
    for (std::size_t i = 0; i < samples.size(); ++i) resampled.push_back(samples[pick(rng)]);
    Pose X = X_ref, B = B_ref;
    if (!refine_lm(resampled, P, in, X, B, 30, huber_delta_px)) continue;
    ts.push_back(X.t);
    const double a = rotation_angle_deg(X_ref.R, X.R);
    rot_sq += a * a;
  }
  stats.runs = static_cast<int>(ts.size());
  if (stats.runs < 2) return stats;
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  for (const auto & t : ts) mean += t;
  mean /= static_cast<double>(ts.size());
  Eigen::Vector3d var = Eigen::Vector3d::Zero();
  for (const auto & t : ts) var += (t - mean).cwiseAbs2();
  stats.t_std_mm = (var / static_cast<double>(ts.size() - 1)).cwiseSqrt();
  stats.rot_rms_deg = std::sqrt(rot_sq / static_cast<double>(ts.size()));
  return stats;
}

// ---------------------------------------------------------------- output

struct ResultMeta {
  std::string method;
  bool refined = false;
  bool diagnostic_only = false;
  std::string session_config_path, camera_config_path;
  double handeye_mean_rms = 0.0;
  double handeye_p95_rms = 0.0;
  int lm_iterations = 0;
  BootstrapStats boot;
  int json_poses = 0;
  int txt_poses = 0;
};

void write_result(const std::string & path, const Config & cfg, const Candidate & result,
                  std::size_t count, double pnp_limit, double board_limit,
                  bool attitude_verified, const ResultMeta & meta)
{
  std::vector<double> R_values, Rgi_values;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) {
      R_values.push_back(result.camera2gimbal.R(r, c));
      Rgi_values.push_back(cfg.R_gimbal2imubody(r, c));
    }
  const std::vector<double> t_values{result.camera2gimbal.t(0) / 1000.0,
                                     result.camera2gimbal.t(1) / 1000.0,
                                     result.camera2gimbal.t(2) / 1000.0};
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "R_gimbal2imubody" << YAML::Value << YAML::Flow << Rgi_values;
  out << YAML::Key << "R_camera2gimbal" << YAML::Value << YAML::Flow << R_values;
  out << YAML::Key << "t_camera2gimbal" << YAML::Value << YAML::Flow << t_values;
  out << YAML::Key << "units" << YAML::Value << "t_camera2gimbal is meters";
  out << YAML::Key << "board_type" << YAML::Value << cfg.board_type;
  out << YAML::Key << "board_inner_corners" << YAML::Value << YAML::Flow << std::vector<int>{cfg.cols, cfg.rows};
  out << YAML::Key << "board_spacing_mm" << YAML::Value << cfg.spacing_mm;
  out << YAML::Key << "camera_config_source" << YAML::Value << meta.camera_config_path;
  out << YAML::Key << "session_config_source" << YAML::Value << meta.session_config_path;
  out << YAML::Key << "diagnostic_only" << YAML::Value << meta.diagnostic_only;
  out << YAML::Key << "samples_used" << YAML::Value << static_cast<int>(count);
  out << YAML::Key << "pose_source" << YAML::Value
      << ("json=" + std::to_string(meta.json_poses) + " txt=" + std::to_string(meta.txt_poses));
  out << YAML::Key << "method" << YAML::Value << meta.method;
  out << YAML::Key << "lm_refined" << YAML::Value << meta.refined;
  out << YAML::Key << "lm_iterations" << YAML::Value << meta.lm_iterations;
  out << YAML::Key << "handeye_reprojection_rms_px" << YAML::Value << meta.handeye_mean_rms;
  out << YAML::Key << "handeye_reprojection_p95_px" << YAML::Value << meta.handeye_p95_rms;
  out << YAML::Key << "pnp_reprojection_limit_px" << YAML::Value << pnp_limit;
  out << YAML::Key << "board_reprojection_limit_px" << YAML::Value << board_limit;
  out << YAML::Key << "fixed_board_reprojection_rms_px" << YAML::Value << result.mean_rms;
  out << YAML::Key << "fixed_board_reprojection_median_px" << YAML::Value << result.median_rms;
  out << YAML::Key << "fixed_board_reprojection_p95_px" << YAML::Value << result.p95_rms;
  out << YAML::Key << "bootstrap_runs" << YAML::Value << meta.boot.runs;
  out << YAML::Key << "bootstrap_t_std_mm" << YAML::Value << YAML::Flow
      << std::vector<double>{meta.boot.t_std_mm(0), meta.boot.t_std_mm(1), meta.boot.t_std_mm(2)};
  out << YAML::Key << "bootstrap_rotation_rms_deg" << YAML::Value << meta.boot.rot_rms_deg;
  out << YAML::Key << "orientation_ambiguity" << YAML::Value
      << (cfg.board_type == "symmetric_circles");
  out << YAML::Key << "attitude_convention_verified" << YAML::Value << attitude_verified;
  out << YAML::Key << "validation" << YAML::Value
      << (meta.diagnostic_only ? "diagnostic_only_unverified" :
          (cfg.board_type == "symmetric_circles" ? "passed_with_orientation_warning" : "passed"));
  out << YAML::EndMap;
  std::ofstream file(path);
  if (!file) throw std::runtime_error("cannot open output file: " + path);
  file << out.c_str() << '\n';
}

std::string resolve_output_path(const std::string & requested, bool allow_overwrite)
{
  const std::string stamp = timestamp_now();
  if (requested.empty()) return "calibration/handeye_result_" + stamp + ".yaml";
  if (!fs::exists(requested) || allow_overwrite) return requested;
  const fs::path p(requested);
  const fs::path alt = p.parent_path() / (p.stem().string() + "_" + stamp + p.extension().string());
  std::cout << "[INFO] " << requested << " already exists; writing to " << alt.string()
            << " instead (pass --allow-overwrite to replace)\n";
  return alt.string();
}

}  // namespace

int main(int argc, char ** argv)
{
  const std::string keys =
    "{help h ? | | show help}"
    "{config c | | camera config; default: saved camera_config.yaml, else configs/calibration.yaml}"
    "{input i | assets/handeye_ros | image and pose folder}"
    "{output o | | result yaml path (default calibration/handeye_result_<time>.yaml)}"
    "{session-config s | | session config; default: saved session_config.yaml, else configs/calibration_session.yaml}"
    "{pose-source | auto | auto: typed pose JSON if present, else wxyz txt; json; txt}"
    "{allow-unverified | false | allow a session marked unverified for offline diagnosis}"
    "{allow-overwrite | false | allow replacing an existing output file}"
    "{no-refine | | skip the Levenberg-Marquardt reprojection refinement}"
    "{bootstrap | 40 | bootstrap resamples for uncertainty (0 disables)}"
    "{huber | 1.0 | Huber threshold in pixels for the refinement}"
    "{pnp-limit | 1.5 | maximum per-image PnP RMS in pixels}"
    "{board-limit | 2.0 | maximum fixed-board p95 RMS in pixels}";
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
    const fs::path input_folder = cli.get<std::string>("input");
    if (!fs::is_directory(input_folder))
      throw std::runtime_error("input folder does not exist: " + input_folder.string());
    std::string config_path = cli.get<std::string>("config");
    if (config_path.empty()) config_path = fs::exists(input_folder / "camera_config.yaml") ?
      (input_folder / "camera_config.yaml").string() : "configs/calibration.yaml";
    Config cfg = load_config(config_path);
    std::string dataset_protocol;
    std::string session_config_path = cli.get<std::string>("session-config");
    if (session_config_path.empty()) session_config_path = fs::exists(input_folder / "session_config.yaml") ?
      (input_folder / "session_config.yaml").string() : "configs/calibration_session.yaml";
    if (fs::exists(input_folder / "dataset.json")) {
      std::ifstream metadata(input_folder / "dataset.json");
      const auto dataset = nlohmann::json::parse(metadata);
      if (dataset.at("protocol") != "sentry_5a02" && dataset.at("protocol") != "ros2_auto_aim")
        throw std::runtime_error("unexpected dataset protocol");
      dataset_protocol=dataset.at("protocol").get<std::string>();
      // Overrides are explicit but cannot silently change calibration geometry.
      const auto saved = YAML::LoadFile((input_folder / "camera_config.yaml").string());
      const auto active = YAML::LoadFile(config_path);
      for (const char * key : {"camera_matrix", "distort_coeffs", "pattern_cols", "pattern_rows",
                               "center_distance_mm", "board_type", "image_rotation_deg"}) {
        if (YAML::Dump(saved[key]) != YAML::Dump(active[key]))
          throw std::runtime_error(std::string("camera config differs from capture: ") + key);
      }
    }
    const bool allow_unverified = cli.get<bool>("allow-unverified");
    const bool allow_overwrite = cli.get<bool>("allow-overwrite");
    const bool do_refine = !cli.has("no-refine");
    const int bootstrap_runs = cli.get<int>("bootstrap");
    const double huber_px = cli.get<double>("huber");
    const std::string pose_source = cli.get<std::string>("pose-source");
    const double pnp_limit = cli.get<double>("pnp-limit");
    const double board_limit = cli.get<double>("board-limit");
    const std::string requested_output = cli.get<std::string>("output");
    if (pose_source != "auto" && pose_source != "json" && pose_source != "txt")
      throw std::runtime_error("--pose-source must be auto, json or txt");
    if (!session_config_path.empty() && !fs::exists(session_config_path)) {
      std::cerr << "[WARN] session config " << session_config_path
                << " not found; verification gates and N.pose.json recomputation disabled\n";
      session_config_path.clear();
    }

    bool attitude_verified = false;
    std::size_t minimum_samples = 20;
    bool inputs_verified = false;
    calibration::AttitudeConvention convention;
    if (!session_config_path.empty()) {
      const YAML::Node session = YAML::LoadFile(session_config_path);
      convention = calibration::load_attitude_convention(session_config_path);
      if (fs::exists(input_folder / "dataset.json")) {
        const auto saved = YAML::LoadFile((input_folder / "session_config.yaml").string());
        if (YAML::Dump(saved["frames"]["R_gimbal2imubody"]) !=
              YAML::Dump(session["frames"]["R_gimbal2imubody"]) ||
            saved["attitude"]["source"].as<std::string>() != convention.source ||
            saved["imu_protocol"]["type"].as<std::string>() !=
              session["imu_protocol"]["type"].as<std::string>())
          throw std::runtime_error("session override changes captured attitude definition/alignment");
      }
      if (convention.source != "quaternion_wxyz" && convention.source != "euler_rad")
        throw std::runtime_error("unsupported attitude source");
      if (fs::exists(input_folder / "dataset.json") && convention.source != "quaternion_wxyz")
        throw std::runtime_error("new dataset requires quaternion_wxyz session");
      if (session["solver"] && session["solver"]["minimum_valid_samples"])
        minimum_samples = session["solver"]["minimum_valid_samples"].as<std::size_t>();
      minimum_samples = std::max<std::size_t>(8, minimum_samples);
      inputs_verified = session["attitude"]["verified"].as<bool>(false) &&
        session["intrinsics"]["verified_for_active_camera"].as<bool>(false) &&
        session["frames"]["R_gimbal2imubody_verified"].as<bool>(false);
      const YAML::Node frames = session["frames"];
      if (frames && frames["R_gimbal2imubody"] && frames["R_gimbal2imubody"].IsSequence()) {
        const auto values = frames["R_gimbal2imubody"].as<std::vector<double>>();
        if (values.size() != 9)
          throw std::runtime_error("session R_gimbal2imubody must contain 9 values");
        cfg.R_gimbal2imubody = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
          values.data());
        if (!cfg.R_gimbal2imubody.allFinite() || std::abs(cfg.R_gimbal2imubody.determinant() - 1.0) > 1e-3 ||
            (cfg.R_gimbal2imubody.transpose() * cfg.R_gimbal2imubody -
             Eigen::Matrix3d::Identity()).norm() > 1e-3)
          throw std::runtime_error("session R_gimbal2imubody is not a valid rotation matrix");
      }
      const YAML::Node attitude = session["attitude"];
      attitude_verified = attitude && attitude["verified"] && attitude["verified"].IsScalar() &&
                          attitude["verified"].as<bool>();
      if (!allow_unverified) {
        const YAML::Node solver = session["solver"];
        const bool reject_unverified =
          !solver || !solver["reject_unverified_attitude"] ||
          !solver["reject_unverified_attitude"].IsScalar() ||
          solver["reject_unverified_attitude"].as<bool>();
        const YAML::Node intrinsics = session["intrinsics"];
        const bool intrinsics_verified =
          intrinsics && intrinsics["verified_for_active_camera"] &&
          intrinsics["verified_for_active_camera"].IsScalar() &&
          intrinsics["verified_for_active_camera"].as<bool>();
        const bool imu_alignment_verified =
          frames && frames["R_gimbal2imubody_verified"] &&
          frames["R_gimbal2imubody_verified"].IsScalar() &&
          frames["R_gimbal2imubody_verified"].as<bool>();
        const bool reject_intrinsics =
          solver && solver["reject_unverified_intrinsics"] &&
          solver["reject_unverified_intrinsics"].IsScalar() &&
          solver["reject_unverified_intrinsics"].as<bool>();
        const bool reject_imu_alignment =
          solver && solver["reject_unverified_imu_alignment"] &&
          solver["reject_unverified_imu_alignment"].IsScalar() &&
          solver["reject_unverified_imu_alignment"].as<bool>();
        if (reject_unverified && !attitude_verified)
          throw std::runtime_error(
            "session attitude convention is unverified; confirm the received quaternion convention "
            "or pass --allow-unverified for diagnosis only");
        if (reject_intrinsics && !intrinsics_verified)
          throw std::runtime_error(
            "session intrinsics are unverified for the active camera; update the session "
            "or pass --allow-unverified for diagnosis only");
        if (reject_imu_alignment && !imu_alignment_verified)
          throw std::runtime_error(
            "R_gimbal2imubody is unverified for this vehicle; update the session "
            "or pass --allow-unverified for diagnosis only");
      }
    }
    if (session_config_path.empty() && !allow_unverified)
      throw std::runtime_error("missing session config; --allow-unverified is for diagnosis only");
    if (pose_source == "json" && session_config_path.empty())
      throw std::runtime_error("--pose-source=json needs a session config with the attitude convention");

    if (!fs::exists(input_folder) || !fs::is_directory(input_folder))
      throw std::runtime_error("input folder does not exist: " + input_folder.string());
    const std::string output_path = resolve_output_path(requested_output, allow_overwrite);
    const auto output_absolute = fs::weakly_canonical(output_path);
    for (const fs::path & source : {fs::path(config_path), fs::path(session_config_path),
                                    input_folder / "camera_config.yaml", input_folder / "session_config.yaml"}) {
      if (!source.empty() && output_absolute == fs::weakly_canonical(source))
        throw std::runtime_error("refusing to overwrite a calibration/session config with result data");
    }
    if (fs::path(output_path).filename() == "standard_mpc.yaml")
      throw std::runtime_error("write a separate result YAML; production config is never updated automatically");
    if (fs::exists(input_folder / "capture_summary.json")) {
      std::ifstream summary_file(input_folder / "capture_summary.json");
      const auto summary = nlohmann::json::parse(summary_file);
      if (summary.value("reference_lost", false) && !allow_unverified)
        throw std::runtime_error("capture reference was lost; use a new dataset or diagnostic override");
    }

    // ---------------------------------------------------------- load samples
    const auto board_points = make_board_points(cfg);
    std::vector<Sample> samples;
    ResultMeta meta;
    meta.diagnostic_only = allow_unverified || !inputs_verified;
    meta.camera_config_path = config_path;
    meta.session_config_path = session_config_path;
    for (const auto & image_path : image_files(input_folder)) {
      const std::string stem = image_path.stem().string();
      Sample sample;
      sample.id = std::stoi(stem);

      Eigen::Quaterniond q;
      bool have_q = false;
      const fs::path json_path = image_path.parent_path() / (stem + ".pose.json");
      if (pose_source != "txt" && !session_config_path.empty() && fs::exists(json_path)) {
        if (!dataset_protocol.empty()) {
          std::ifstream record_file(json_path);
          const auto record=nlohmann::json::parse(record_file);
          if (record.value("protocol",std::string())!=dataset_protocol)
            throw std::runtime_error("mixed ROS/serial dataset at sample "+stem);
        }
        if (read_pose_json(json_path, convention, q)) {
          have_q = true;
          ++meta.json_poses;
        }
      }
      if (have_q && fs::exists(image_path.parent_path() / (stem + ".txt"))) {
        Eigen::Quaterniond q_txt;
        if (!read_quaternion_txt(image_path.parent_path() / (stem + ".txt"), q_txt) ||
            q.angularDistance(calibration::validated_quaternion(q_txt)) > 1e-6)
          throw std::runtime_error("pose JSON/TXT mismatch at sample " + stem);
      }
      if (!have_q && pose_source != "json") {
        have_q = read_quaternion_txt(image_path.parent_path() / (stem + ".txt"), q);
        if (have_q) ++meta.txt_poses;
      }
      if (!have_q || !quaternion_to_gimbal2world(q, cfg.R_gimbal2imubody, sample.R_gimbal2world)) {
        std::cerr << "[SKIP] " << sample.id << " missing or invalid pose\n";
        continue;
      }
      const cv::Mat image = cv::imread(image_path.string(), cv::IMREAD_COLOR);
      if (image.empty()) {
        std::cerr << "[SKIP] " << sample.id << " image read failed\n";
        continue;
      }
      if (!solve_board_pose(image, cfg, board_points, sample.image_points,
                            sample.R_board2camera, sample.t_board2camera, sample.pnp_rms_px)) {
        std::cerr << "[SKIP] " << sample.id << " board/PnP failed\n";
        continue;
      }
      if (sample.pnp_rms_px > pnp_limit) {
        std::cerr << "[SKIP] " << sample.id << " PnP RMS " << sample.pnp_rms_px << " px\n";
        continue;
      }
      samples.push_back(std::move(sample));
    }
    std::cout << "[INFO] valid samples: " << samples.size() << " (pose from json="
              << meta.json_poses << ", txt=" << meta.txt_poses << ")\n";
    if (samples.size() < minimum_samples)
      throw std::runtime_error("fewer valid samples than solver.minimum_valid_samples=" +
                               std::to_string(minimum_samples));
    if (cfg.board_type == "symmetric_circles")
      std::cout << "[WARN] symmetric circle grid has a 180-degree orientation ambiguity\n";
    check_excitation(samples);

    // ---------------------------------------------------------- hand-eye + outlier rejection
    constexpr int kMaxRounds = 4;
    Candidate best;
    for (int round = 0; round < kMaxRounds; ++round) {
      std::cout << "[SOLVE] round " << round + 1 << " with " << samples.size() << " samples\n";
      best = solve_handeye_best(samples, board_points, cfg, true);
      if (!best.valid) throw std::runtime_error("all hand-eye methods failed");
      std::cout << "[CHECK] round " << round + 1 << " best=" << best.method << " mean="
                << best.mean_rms << " px, p95=" << best.p95_rms << " px\n";
      if (best.p95_rms <= board_limit || round == kMaxRounds - 1) break;
      const double cutoff = std::max(board_limit, best.median_rms * 2.5);
      std::vector<Sample> filtered;
      for (std::size_t i = 0; i < samples.size(); ++i) {
        if (best.frame_rms[i] <= cutoff) filtered.push_back(samples[i]);
        else std::cout << "  [DROP] id=" << samples[i].id << " rms=" << best.frame_rms[i] << " px\n";
      }
      if (filtered.size() == samples.size()) break;  // nothing left to reject
      if (filtered.size() < minimum_samples)
        throw std::runtime_error("fixed-board residual is too high; check board, timing, axes and indexing");
      samples = std::move(filtered);
      check_excitation(samples);
    }
    meta.method = best.method;
    meta.handeye_mean_rms = best.mean_rms;
    meta.handeye_p95_rms = best.p95_rms;

    // ---------------------------------------------------------- LM refinement
    Candidate final_result = best;
    const Intrinsics intr = make_intrinsics(cfg.camera_matrix, cfg.distortion);
    std::vector<Eigen::Vector3d> P;
    for (const auto & p : board_points) P.emplace_back(p.x, p.y, p.z);
    const bool distortion_supported = cfg.distortion.total() <= 5;
    if (do_refine && !distortion_supported)
      std::cerr << "[WARN] distortion model has more than 5 coefficients; LM refinement skipped\n";
    if (do_refine && distortion_supported) {
      Pose X = best.camera2gimbal;
      Pose B = best.board2world;
      int iterations = 0;
      if (refine_lm(samples, P, intr, X, B, 100, huber_px, &iterations)) {
        Candidate refined = evaluate_fixed(samples, board_points, cfg.camera_matrix,
                                           cfg.distortion, X, B, best.method + "+LM");
        std::cout << std::fixed << std::setprecision(3)
                  << "[REFINE] LM " << iterations << " iterations: median " << best.median_rms
                  << " -> " << refined.median_rms << " px, p95 " << best.p95_rms << " -> "
                  << refined.p95_rms << " px; change dR="
                  << rotation_angle_deg(best.camera2gimbal.R, X.R) << " deg, dt="
                  << std::setprecision(2) << (X.t - best.camera2gimbal.t).norm() << " mm\n";
        if (refined.valid && refined.median_rms <= best.median_rms + 1e-9) {
          final_result = refined;
          meta.refined = true;
          meta.lm_iterations = iterations;
          meta.method = refined.method;
        } else {
          std::cerr << "[WARN] LM did not improve the median residual; keeping the hand-eye result\n";
        }
      } else {
        std::cerr << "[WARN] LM refinement failed; keeping the hand-eye result\n";
      }
    }

    if (final_result.p95_rms > board_limit)
      throw std::runtime_error("fixed-board validation failed (p95 above --board-limit)");

    // ---------------------------------------------------------- uncertainty
    if (bootstrap_runs > 0 && distortion_supported) {
      meta.boot = bootstrap(samples, P, intr, final_result.camera2gimbal,
                            final_result.board2world, bootstrap_runs, huber_px);
      std::cout << std::fixed << std::setprecision(2) << "[BOOTSTRAP] " << meta.boot.runs
                << " runs: t std (mm) = [" << meta.boot.t_std_mm.transpose()
                << "], rotation rms = " << std::setprecision(3) << meta.boot.rot_rms_deg << " deg\n";
    }

    // ---------------------------------------------------------- report
    std::cout << "[FRAMES] per-frame fixed-board RMS (px):\n";
    for (std::size_t i = 0; i < samples.size(); ++i)
      std::cout << "  id=" << std::setw(3) << samples[i].id << "  " << std::setprecision(3)
                << final_result.frame_rms[i] << '\n';

    const fs::path output_parent = fs::path(output_path).parent_path();
    if (!output_parent.empty()) fs::create_directories(output_parent);
    write_result(output_path, cfg, final_result, samples.size(), pnp_limit, board_limit,
                 attitude_verified, meta);

    const Eigen::Matrix3d & R = final_result.camera2gimbal.R;
    const Eigen::Vector3d t_m = final_result.camera2gimbal.t / 1000.0;
    std::cout << std::setprecision(8) << "R_camera2gimbal: [" << R(0, 0) << ", " << R(0, 1)
              << ", " << R(0, 2) << ", " << R(1, 0) << ", " << R(1, 1) << ", " << R(1, 2) << ", "
              << R(2, 0) << ", " << R(2, 1) << ", " << R(2, 2) << "]\n"
              << std::setprecision(6) << "t_camera2gimbal: [" << t_m(0) << ", " << t_m(1) << ", "
              << t_m(2) << "]\n"
              << (meta.diagnostic_only ? "[DIAGNOSTIC ONLY] " : "[PASS] ") << meta.method << ", " << samples.size() << " samples, median "
              << std::setprecision(3) << final_result.median_rms << " px, p95 "
              << final_result.p95_rms << " px -> " << output_path << '\n';
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "[FAIL] " << error.what() << '\n';
    return 2;
  }
}
