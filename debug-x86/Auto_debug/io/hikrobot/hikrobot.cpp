#include "hikrobot.hpp"

#include <libusb-1.0/libusb.h>

#include <cmath>

#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace
{
// read_settings() 在相机读不到参数时会把字段留成 null；nlohmann 的 value() 遇到
// null 会抛 type_error，这里统一做安全取值（相机掉线时返回 fallback 而不是崩溃）。
double json_double(const nlohmann::json & value, const std::string & key, double fallback)
{
  if (!value.contains(key) || !value[key].is_number()) return fallback;
  return value[key].get<double>();
}
}  // namespace

namespace io
{
HikRobot::HikRobot(double exposure_ms, double gain, const std::string & vid_pid)
: exposure_us_(exposure_ms * 1e3), gain_(gain), daemon_quit_(false),
  queue_(4, [this] { ++queue_dropped_frames_; }), vid_(-1), pid_(-1)
{
  set_vid_pid(vid_pid);
  if (libusb_init(NULL)) tools::logger()->warn("Unable to init libusb!");

  daemon_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's daemon thread started.");

    capture_start();

    while (!daemon_quit_) {
      std::this_thread::sleep_for(100ms);

      if (capturing_) continue;

      const bool reset_camera = grabbing_;
      capture_stop();
      if (reset_camera) {
        reset_usb();
        std::this_thread::sleep_for(500ms);
      }
      capture_start();
      if (!grabbing_) std::this_thread::sleep_for(500ms);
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
  queue_.pop(data);

  img = data.img;
  timestamp = data.timestamp;
  ++delivered_frames_;
}

bool HikRobot::read_for(
  cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, nlohmann::json & metadata,
  std::chrono::milliseconds timeout)
{
  CameraData data;
  if (!queue_.pop_for(data, timeout)) {
    img.release();
    metadata = nullptr;
    return false;
  }
  img = std::move(data.img);
  timestamp = data.timestamp;
  metadata = std::move(data.metadata);
  ++delivered_frames_;
  return true;
}

nlohmann::json HikRobot::diagnostics() const
{
  std::lock_guard<std::mutex> lock(settings_mutex_);
  return {
    {"available", true}, {"backend", "hikrobot"}, {"capturing", capturing_.load()},
    {"sdk_read_attempts", capture_attempts_.load()}, {"sdk_read_failures", capture_failures_.load()},
    {"captured_frames", captured_frames_.load()}, {"delivered_frames", delivered_frames_.load()},
    {"queue_dropped_frames", queue_dropped_frames_.load()}, {"queue_policy", "drop_newest"},
    {"image_conversion_failures", conversion_failures_.load()}, {"actual_settings", settings_}};
}

void HikRobot::read_settings()
{
  nlohmann::json settings = {
    {"exposure_us", nullptr}, {"gain", nullptr}, {"exposure_auto_mode", nullptr},
    {"gain_auto_mode", nullptr}, {"gamma", nullptr}, {"white_balance_auto_mode", nullptr},
    {"width", nullptr}, {"height", nullptr}, {"resulting_fps", nullptr},
    {"device_serial", nullptr}, {"device_model", nullptr}};
  for (const auto & key : {"ExposureTime", "Gain", "Gamma", "ResultingFrameRate"}) {
    MVCC_FLOATVALUE value{};
    if (MV_CC_GetFloatValue(handle_, key, &value) == MV_OK && std::isfinite(value.fCurValue)) {
      if (key == std::string("ExposureTime")) settings["exposure_us"] = value.fCurValue;
      else if (key == std::string("Gain")) settings["gain"] = value.fCurValue;
      else if (key == std::string("Gamma")) settings["gamma"] = value.fCurValue;
      else settings["resulting_fps"] = value.fCurValue;
    }
  }
  for (const auto & key : {"ExposureAuto", "GainAuto", "BalanceWhiteAuto"}) {
    MVCC_ENUMVALUE value{};
    if (MV_CC_GetEnumValue(handle_, key, &value) == MV_OK) {
      if (key == std::string("ExposureAuto")) settings["exposure_auto_mode"] = value.nCurValue;
      else if (key == std::string("GainAuto")) settings["gain_auto_mode"] = value.nCurValue;
      else settings["white_balance_auto_mode"] = value.nCurValue;
    }
  }
  for (const auto & key : {"Width", "Height"}) {
    MVCC_INTVALUE value{};
    if (MV_CC_GetIntValue(handle_, key, &value) == MV_OK) {
      settings[key == std::string("Width") ? "width" : "height"] = value.nCurValue;
    }
  }
  for (const auto & key : {"DeviceSerialNumber", "DeviceModelName"}) {
    MVCC_STRINGVALUE value{};
    if (MV_CC_GetStringValue(handle_, key, &value) == MV_OK) {
      settings[key == std::string("DeviceSerialNumber") ? "device_serial" : "device_model"] =
        std::string(value.chCurValue);
    }
  }
  settings["readback_host_steady_ns"] = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  std::lock_guard<std::mutex> lock(settings_mutex_);
  settings_ = std::move(settings);
}

nlohmann::json HikRobot::settings() const
{
  std::lock_guard<std::mutex> lock(settings_mutex_);
  return settings_;
}

nlohmann::json HikRobot::info() const
{
  auto s = settings();
  s["sdk"] = "MVS";
  s["handle_open"] = device_open_;
  s["grabbing"] = grabbing_;
  return s;
}

nlohmann::json HikRobot::float_range(const std::string & name) const
{
  MVCC_FLOATVALUE value{};
  if (MV_CC_GetFloatValue(handle_, name.c_str(), &value) != MV_OK) {
    return {{"supported", false}, {"key", name}};
  }
  return {{"supported", true},
          {"key", name},
          {"min", value.fMin},
          {"max", value.fMax},
          {"step", nullptr},
          {"current", value.fCurValue}};
}

bool HikRobot::set_exposure_us(double exposure_us)
{
  const auto range = float_range("ExposureTime");
  if (!range.value("supported", false) || exposure_us < range["min"].get<double>() ||
      exposure_us > range["max"].get<double>()) {
    return false;
  }
  set_float_value("ExposureTime", exposure_us);
  read_settings();
  const auto actual = json_double(settings(), "exposure_us", -1.0);
  return std::abs(actual - exposure_us) <= std::max(1.0, exposure_us * 0.02);
}

bool HikRobot::set_gain_db(double gain_db)
{
  const auto range = float_range("Gain");
  if (!range.value("supported", false) || gain_db < range["min"].get<double>() ||
      gain_db > range["max"].get<double>()) {
    return false;
  }
  set_float_value("Gain", gain_db);
  read_settings();
  const auto actual = json_double(settings(), "gain", -1.0);
  return std::abs(actual - gain_db) <= std::max(0.1, std::abs(gain_db) * 0.02);
}

bool HikRobot::set_frame_rate(double fps)
{
  if (fps <= 0) return false;
  MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
  MV_CC_SetFrameRate(handle_, static_cast<float>(fps));
  read_settings();
  const auto actual = json_double(settings(), "resulting_fps", -1.0);
  return std::abs(actual - fps) <= std::max(0.5, fps * 0.05);
}

bool HikRobot::lock_white_balance()
{
  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_OFF);
  read_settings();
  const auto mode = json_double(settings(), "white_balance_auto_mode", -1.0);
  return mode == static_cast<double>(MV_BALANCEWHITE_AUTO_OFF);
}


void HikRobot::capture_start()
{
  if (handle_) {
    tools::logger()->warn("HikRobot handle is still active; refusing to overwrite it.");
    return;
  }

  capturing_ = false;
  capture_quit_ = false;

  unsigned int ret;

  MV_CC_DEVICE_INFO_LIST device_list{};
  ret = MV_CC_EnumDevices(MV_USB_DEVICE, &device_list);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_EnumDevices failed: {:#x}", ret);
    return;
  }

  if (device_list.nDeviceNum == 0) {
    tools::logger()->warn("Not found camera!");
    return;
  }

  if (!device_list.pDeviceInfo[0]) {
    tools::logger()->warn("MV_CC_EnumDevices returned a null device info pointer.");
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
  device_open_ = true;

  set_enum_value("TriggerMode", MV_TRIGGER_MODE_OFF);
  set_enum_value("BalanceWhiteAuto", MV_BALANCEWHITE_AUTO_CONTINUOUS);
  set_enum_value("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum_value("GainAuto", MV_GAIN_MODE_OFF);
  set_float_value("ExposureTime", exposure_us_);
  set_float_value("Gain", gain_);
  MV_CC_SetFrameRate(handle_, 150);
  read_settings();

  ret = MV_CC_StartGrabbing(handle_);
  if (ret != MV_OK) {
    tools::logger()->warn("MV_CC_StartGrabbing failed: {:#x}", ret);
    return;
  }
  grabbing_ = true;

  capture_thread_ = std::thread{[this] {
    tools::logger()->info("HikRobot's capture thread started.");

    capturing_ = true;

    MV_FRAME_OUT raw{};
    auto last_settings_read = std::chrono::steady_clock::now();

    while (!capture_quit_) {
      std::this_thread::sleep_for(1ms);

      unsigned int ret;
      unsigned int nMsec = 100;

      ++capture_attempts_;
      ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      if (ret != MV_OK) {
        ++capture_failures_;
        tools::logger()->warn("MV_CC_GetImageBuffer failed: {:#x}", ret);
        break;
      }

      auto timestamp = std::chrono::steady_clock::now();
      ++captured_frames_;
      cv::Mat img(cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight), CV_8U, raw.pBufAddr);

      const auto & frame_info = raw.stFrameInfo;
      auto pixel_type = frame_info.enPixelType;
      cv::Mat dst_image;
      const static std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
        {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
        {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
        {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
        {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}};
      try {
        cv::cvtColor(img, dst_image, type_map.at(pixel_type));
      } catch (const std::exception & error) {
        ++conversion_failures_;
        MV_CC_FreeImageBuffer(handle_, &raw);
        tools::logger()->warn("HikRobot image conversion failed: {}", error.what());
        break;
      }
      img = dst_image;

      if (timestamp - last_settings_read >= 1s) {
        read_settings();
        last_settings_read = timestamp;
      }
      const auto received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        timestamp.time_since_epoch()).count();
      auto device_timestamp =
        (static_cast<std::uint64_t>(frame_info.nDevTimeStampHigh) << 32) |
        static_cast<std::uint64_t>(frame_info.nDevTimeStampLow);
      auto status = diagnostics();
      nlohmann::json metadata = {
        {"camera_frame_number", frame_info.nFrameNum},
        {"device_timestamp_raw", device_timestamp}, {"device_timestamp_unit", nullptr},
        {"sdk_host_timestamp_raw", frame_info.nHostTimeStamp},
        {"host_receive_steady_ns", received_ns}, {"capture_time_steady_ns", nullptr},
        {"clock_alignment", "unavailable_device_and_sdk_timestamps_not_aligned_to_host_steady"},
        {"actual_settings", status["actual_settings"]}};
      queue_.push({img, timestamp, std::move(metadata)});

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

  if (!handle_) {
    capturing_ = false;
    return;
  }

  unsigned int ret;

  if (grabbing_) {
    ret = MV_CC_StopGrabbing(handle_);
    if (ret == MV_OK)
      grabbing_ = false;
    else
      tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);
  }

  if (device_open_) {
    ret = MV_CC_CloseDevice(handle_);
    if (ret == MV_OK)
      device_open_ = false;
    else
      tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);
  }

  ret = MV_CC_DestroyHandle(handle_);
  if (ret == MV_OK) {
    handle_ = nullptr;
    device_open_ = false;
    grabbing_ = false;
  } else {
    tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);
  }
  capturing_ = false;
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
