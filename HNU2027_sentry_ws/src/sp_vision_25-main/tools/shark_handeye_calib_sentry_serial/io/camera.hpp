#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>

namespace io
{
struct CameraInfo { int width=0, height=0, offset_x=0, offset_y=0, rotation_deg=0; };

class CameraBase
{
public:
  virtual ~CameraBase() = default;
  virtual CameraInfo info() const { return {}; }
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
};

class Camera
{
public:
  Camera(const std::string & config_path);
  CameraInfo info() const { return camera_->info(); }
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP