#include "hikrobot.hpp"

#include <cstdlib>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <libusb-1.0/libusb.h>

#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace io
{
HikRobot::HikRobot(double exposure_ms, double gain, const std::string & vid_pid, double frame_rate, const std::string & config_path)
: exposure_us_(exposure_ms * 1e3), gain_(gain), frame_rate_(frame_rate), queue_(1), daemon_quit_(false), vid_(-1), pid_(-1)
{
  const auto cfg = YAML::LoadFile(config_path);
  const auto roi = cfg["hardware_roi"];
  if (roi) {
    apply_roi_ = roi["apply"].as<bool>(false);
    roi_width_ = roi["width"].as<int>(1624);
    roi_height_ = roi["height"].as<int>(1240);
    offset_x_ = roi["offset_x"].as<int>(0);
    offset_y_ = roi["offset_y"].as<int>(0);
  }
  expected_width_ = cfg["image_width"].as<int>(1624);
  expected_height_ = cfg["image_height"].as<int>(1240);
  rotation_deg_ = cfg["image_rotation_deg"].as<int>(0);
  if (cfg["expected_offset_x"] && !cfg["expected_offset_x"].IsNull())
    expected_offset_x_ = cfg["expected_offset_x"].as<int>();
  if (cfg["expected_offset_y"] && !cfg["expected_offset_y"].IsNull())
    expected_offset_y_ = cfg["expected_offset_y"].as<int>();
  if (rotation_deg_ != 0 && rotation_deg_ != 180)
    throw std::runtime_error("image_rotation_deg must be 0 or 180");
  setenv("MVCAM_COMMON_RUNENV", "/opt/MVS/lib", 0);
  set_vid_pid(vid_pid);
  if (libusb_init(NULL)) tools::logger()->warn("Unable to init libusb!");

  daemon_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's daemon thread started.");

    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);

      if (capturing_) continue;

      capture_stop();
      reset_usb();
      capture_start();
    }

    capture_stop();

    tools::logger()->info("HikRobot's daemon thread stopped.");
  }};
}

HikRobot::~HikRobot()
{
  daemon_quit_ = true;
  if (daemon_thread_.joinable()) daemon_thread_.join();
  tools::logger()->info("HikRobot destructed.");
}

void HikRobot::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  CameraData data;
  if (!queue_.pop_for(data, 1500ms))
    throw std::runtime_error("camera timeout; check connection, active ROI and SDK logs");

  img = data.img;
  timestamp = data.timestamp;
}

void HikRobot::capture_start()
{
  capturing_ = false;
  capture_quit_ = false;

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list;
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_EnumDevices failed: {:#x}", ret);
    return;
  }

  if (device_list.nDeviceNum == 0) {
    tools::logger()->warn("Not found camera!");
    return;
  }

  ret = MV_CC_CreateHandle(&handle_, device_list.pDeviceInfo[0]);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_CreateHandle failed: {:#x}", ret);
    return;
  }

  ret = MV_CC_OpenDevice(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_OpenDevice failed: {:#x}", ret);
    return;
  }

  if (apply_roi_) {
    const auto set_int = [&](const char * key, int value) {
      return MV_CC_SetIntValue(handle_, key, value) == MV_OK;
    };
    if (!set_int("OffsetX", 0) || !set_int("OffsetY", 0) ||
        !set_int("Width", roi_width_) || !set_int("Height", roi_height_) ||
        !set_int("OffsetX", offset_x_) || !set_int("OffsetY", offset_y_)) {
      tools::logger()->error("Failed to apply requested hardware ROI");
      capture_stop();
      return;
    }
  }
  CameraInfo active;
  active.rotation_deg = rotation_deg_;
  const auto get_int = [&](const char * key, int & value) {
    MVCC_INTVALUE result{};
    if (MV_CC_GetIntValue(handle_, key, &result) != MV_OK) return false;
    value = static_cast<int>(result.nCurValue);
    return true;
  };
  if (!get_int("Width", active.width) || !get_int("Height", active.height) ||
      !get_int("OffsetX", active.offset_x) || !get_int("OffsetY", active.offset_y)) {
    tools::logger()->error("Cannot query active camera ROI");
    capture_stop();
    return;
  }
  tools::logger()->info("Active camera: {}x{}, OffsetX={}, OffsetY={}, rotation={} deg",
    active.width, active.height, active.offset_x, active.offset_y, active.rotation_deg);
  if (active.width != expected_width_ || active.height != expected_height_ ||
      (expected_offset_x_ >= 0 && active.offset_x != expected_offset_x_) ||
      (expected_offset_y_ >= 0 && active.offset_y != expected_offset_y_)) {
    tools::logger()->error("Active ROI differs from calibration config; refusing capture");
    capture_stop();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(info_mutex_);
    info_ = active;
  }

  set_enum_value("TriggerMode", 0);
  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
  set_float_value("ExposureTime", exposure_us_);
  set_float_value("Gain", gain_);
  set_float_value("AcquisitionFrameRate", frame_rate_);

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
    return;
  }

  capture_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's capture thread started.");

    capturing_ = true;

    MV_FRAME_OUT raw{};
    MV_CC_PIXEL_CONVERT_PARAM cvt_param;

    while (!capture_quit_) {
      std::this_thread::sleep_for(1ms);

      unsigned int ret;
      unsigned int nMsec = 1000;

      ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_GetImageBuffer failed: {:#x}", ret);
        break;
      }

      auto timestamp = std::chrono::steady_clock::now();

      // Same owned BGR conversion as selected sp_vision; no SDK buffer aliases.
      cv::Mat img(raw.stFrameInfo.nHeight, raw.stFrameInfo.nWidth, CV_8UC3);
      MV_CC_PIXEL_CONVERT_PARAM convert{};
      convert.nWidth = raw.stFrameInfo.nWidth;
      convert.nHeight = raw.stFrameInfo.nHeight;
      convert.pSrcData = raw.pBufAddr;
      convert.nSrcDataLen = raw.stFrameInfo.nFrameLen;
      convert.enSrcPixelType = raw.stFrameInfo.enPixelType;
      convert.pDstBuffer = img.data;
      convert.nDstBufferSize = img.total() * img.elemSize();
      convert.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
      if (MV_CC_ConvertPixelType(handle_, &convert) == MV_OK) {
        if (rotation_deg_ == 180) cv::rotate(img, img, cv::ROTATE_180);
        queue_.push({img, timestamp});
      } else tools::logger()->warn("Pixel conversion failed");

      ret = MV_CC_FreeImageBuffer(handle_, &raw);
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
        break;
      }
    }

    capturing_ = false;
    tools::logger()->info("HikRobot's capture thread stopped.");
  }};
}

void HikRobot::capture_stop()
{
  capture_quit_ = true;
  if (capture_thread_.joinable()) capture_thread_.join();

  if (!handle_) return;
  (void)MV_CC_StopGrabbing(handle_);
  (void)MV_CC_CloseDevice(handle_);
  (void)MV_CC_DestroyHandle(handle_);
  handle_ = nullptr;
}

CameraInfo HikRobot::info() const
{
  std::lock_guard<std::mutex> lock(info_mutex_);
  return info_;
}

void HikRobot::set_float_value(const std::string & name, double value)
{
  unsigned int ret;

  ret = MV_CC_SetFloatValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetFloatValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_enum_value(const std::string & name, unsigned int value)
{
  unsigned int ret;

  ret = MV_CC_SetEnumValue(handle_, name.c_str(), value);

  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_SetEnumValue(\"{}\", {}) failed: {:#x}", name, value, ret);
    return;
  }
}

void HikRobot::set_vid_pid(const std::string & vid_pid)
{
  auto index = vid_pid.find(':');
  if (index == std::string::npos) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
    return;
  }

  auto vid_str = vid_pid.substr(0, index);
  auto pid_str = vid_pid.substr(index + 1);

  try {
    vid_ = std::stoi(vid_str, 0, 16);
    pid_ = std::stoi(pid_str, 0, 16);
  } catch (const std::exception &) {
    tools::logger()->warn("Invalid vid_pid: \"{}\"", vid_pid);
  }
}

void HikRobot::reset_usb() const
{
  if (vid_ == -1 || pid_ == -1) return;

  // https://github.com/ralight/usb-reset/blob/master/usb-reset.c
  auto handle = libusb_open_device_with_vid_pid(NULL, vid_, pid_);
  if (!handle) {
    tools::logger()->warn("Unable to open usb!");
    return;
  }

  if (libusb_reset_device(handle))
    tools::logger()->warn("Unable to reset usb!");
  else
    tools::logger()->info("Reset usb successfully :)");

  libusb_close(handle);
}

}  // namespace io