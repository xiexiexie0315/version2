#ifndef IO__HIKROBOT_HPP
#define IO__HIKROBOT_HPP

#include <atomic>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <mutex>

#include "MvCameraControl.h"
#include "io/camera.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
class HikRobot : public CameraBase
{
public:
  HikRobot(double exposure_ms, double gain, const std::string & vid_pid, double frame_rate, const std::string & config_path);
  ~HikRobot() override;
  CameraInfo info() const override;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
  };

  bool apply_roi_ = false;
  int roi_width_ = 1624, roi_height_ = 1240, offset_x_ = 0, offset_y_ = 0;
  int expected_width_ = 1624, expected_height_ = 1240, rotation_deg_ = 0;
  int expected_offset_x_ = -1, expected_offset_y_ = -1;
  mutable std::mutex info_mutex_;
  CameraInfo info_;
  double exposure_us_;
  double gain_;
  double frame_rate_;

  std::thread daemon_thread_;
  std::atomic<bool> daemon_quit_;

  void * handle_ = nullptr;
  std::thread capture_thread_;
  std::atomic<bool> capturing_{false};
  std::atomic<bool> capture_quit_{false};
  tools::ThreadSafeQueue<CameraData, true> queue_;

  int vid_, pid_;

  void capture_start();
  void capture_stop();

  void set_float_value(const std::string & name, double value);
  void set_enum_value(const std::string & name, unsigned int value);

  void set_vid_pid(const std::string & vid_pid);
  void reset_usb() const;
};

}  // namespace io

#endif  // IO__HIKROBOT_HPP