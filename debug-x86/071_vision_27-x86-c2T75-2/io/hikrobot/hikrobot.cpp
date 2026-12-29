#include "hikrobot.hpp"

#include <libusb-1.0/libusb.h>

#include <cmath>
#include <functional>
#include <thread>
#include <utility>

#include "tools/logger.hpp"

using namespace std::chrono_literals;

namespace io
{
namespace
{
template <typename Function>
class ScopeExit
{
public:
  explicit ScopeExit(Function function) : function_(std::move(function)) {}
  ScopeExit(const ScopeExit &) = delete;
  ScopeExit & operator=(const ScopeExit &) = delete;
  ~ScopeExit() noexcept
  {
    if (active_) (void)function_();
  }

  auto run()
  {
    active_ = false;
    return function_();
  }

private:
  Function function_;
  bool active_ = true;
};
}  // namespace

HikRobot::HikRobot(
  double exposure_ms, double gain, const std::string & vid_pid,
  std::chrono::milliseconds no_frame_reconnect_after)
: exposure_us_(exposure_ms * 1e3), gain_(gain),
  no_frame_reconnect_after_(no_frame_reconnect_after), daemon_quit_(false),
  queue_(1, [this] { ++queue_dropped_frames_; }), vid_(-1), pid_(-1)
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
  stop();
  tools::logger()->info("HikRobot destructed.");
}

void HikRobot::stop()
{
  const auto stop_start = std::chrono::steady_clock::now();
  const auto thread_id = std::hash<std::thread::id>{}(std::this_thread::get_id());
  tools::logger()->info("[camera.shutdown] enter stage=daemon_thread_join thread_id_hash={}", thread_id);
  daemon_quit_ = true;
  if (daemon_thread_.joinable()) daemon_thread_.join();
  tools::logger()->info("[camera.shutdown] complete stage=daemon_thread_join duration_ms={} thread_id_hash={}",
                        std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - stop_start).count(), thread_id);

  const auto drain_start = std::chrono::steady_clock::now();
  tools::logger()->info("[camera.shutdown] enter stage=queue_drain thread_id_hash={}", thread_id);
  while (!queue_.empty()) {
    (void)queue_.pop();
    ++shutdown_pending_frames_;
  }
  sdk_buffer_unreturned_at_shutdown_ = captured_frames_.load() - sdk_buffer_returned_frames_.load();
  camera_stop_complete_ = true;
  tools::logger()->info("[camera.shutdown] complete stage=queue_drain duration_ms={} unreturned_sdk_buffers={} thread_id_hash={}",
                        std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - drain_start).count(),
                        sdk_buffer_unreturned_at_shutdown_.load(), thread_id);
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
  metadata["camera_queue_dequeue_steady_ns"] = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  ++delivered_frames_;
  return true;
}

nlohmann::json HikRobot::diagnostics() const
{
  std::lock_guard<std::mutex> lock(settings_mutex_);
  const auto captured = captured_frames_.load();
  const auto sdk_returned = sdk_buffer_returned_frames_.load();
  const auto sdk_release_attempts = sdk_buffer_release_attempts_.load();
  const auto sdk_release_failures = sdk_buffer_release_failures_.load();
  const auto sdk_release_inflight = sdk_buffer_release_inflight_.load();
  const auto converted = converted_frames_.load();
  const auto conversion_failed = conversion_failures_.load();
  const auto queue_pushed = queue_pushed_frames_.load();
  const auto delivered = delivered_frames_.load();
  const auto queue_dropped = queue_dropped_frames_.load();
  const auto shutdown_pending = shutdown_pending_frames_.load();
  const auto queue_depth = queue_.size();
  const auto capture_attempts = capture_attempts_.load();
  const auto capture_failed = capture_failures_.load();
  return {
    {"available", true}, {"backend", "hikrobot"}, {"capturing", capturing_.load()},
    {"sdk_read_attempts", capture_attempts}, {"sdk_read_failures", capture_failed},
    {"sdk_read_unaccounted_frames", static_cast<std::int64_t>(capture_attempts) -
       static_cast<std::int64_t>(captured) - static_cast<std::int64_t>(capture_failed) -
       static_cast<std::int64_t>(capture_stop_wakeups_.load())},
    {"sdk_read_stop_wakeups", capture_stop_wakeups_.load()},
    {"captured_frames", captured}, {"sdk_buffer_acquired_frames", captured},
    {"sdk_buffer_release_attempts", sdk_release_attempts},
    {"sdk_buffer_returned_frames", sdk_returned},
    {"sdk_buffer_release_failures", sdk_release_failures},
    {"sdk_buffer_outstanding_frames", captured - sdk_returned},
    {"sdk_buffer_release_unaccounted_frames", static_cast<std::int64_t>(sdk_release_attempts) -
       static_cast<std::int64_t>(sdk_returned) - static_cast<std::int64_t>(sdk_release_failures) -
       static_cast<std::int64_t>(sdk_release_inflight)},
    {"sdk_buffer_last_release_error_code", sdk_buffer_last_release_error_.load() == 0
       ? nlohmann::json(nullptr) : nlohmann::json(sdk_buffer_last_release_error_.load())},
    {"sdk_buffer_unreturned_at_shutdown_frames", camera_stop_complete_.load()
       ? nlohmann::json(sdk_buffer_unreturned_at_shutdown_.load()) : nlohmann::json(nullptr)},
    {"converted_frames", converted},
    {"delivered_frames", delivered}, {"queue_pushed_frames", queue_pushed},
    {"queue_dropped_frames", queue_dropped}, {"queue_dropped_oldest_frames", queue_dropped},
    {"queue_shutdown_pending_frames", shutdown_pending}, {"queue_depth", queue_depth},
    {"queue_capacity", 1}, {"queue_policy", "drop_oldest"},
    {"image_conversion_failures", conversion_failed},
    {"capture_conversion_unaccounted_frames",
     static_cast<std::int64_t>(captured) - static_cast<std::int64_t>(converted) -
       static_cast<std::int64_t>(conversion_failed) -
       static_cast<std::int64_t>(capture_frame_processing_failures_.load()) -
       static_cast<std::int64_t>(capture_frame_inflight_.load())},
    {"capture_frame_processing_failures", capture_frame_processing_failures_.load()},
    {"converted_delivery_failures", converted_delivery_failures_.load()},
    {"converted_delivery_unaccounted_frames", static_cast<std::int64_t>(converted) -
       static_cast<std::int64_t>(queue_pushed) -
       static_cast<std::int64_t>(converted_delivery_failures_.load()) -
       static_cast<std::int64_t>(converted_delivery_inflight_.load())},
    {"camera_queue_unaccounted_frames",
     static_cast<std::int64_t>(queue_pushed) - static_cast<std::int64_t>(delivered) -
       static_cast<std::int64_t>(queue_dropped) - static_cast<std::int64_t>(shutdown_pending) -
       static_cast<std::int64_t>(queue_depth)},
    {"actual_settings", settings_}};
}

void HikRobot::read_settings()
{
  nlohmann::json settings = {
    {"exposure_us", nullptr}, {"gain", nullptr}, {"exposure_auto_mode", nullptr},
    {"gain_auto_mode", nullptr}};
  for (const auto & key : {"ExposureTime", "Gain"}) {
    MVCC_FLOATVALUE value{};
    if (MV_CC_GetFloatValue(handle_, key, &value) == MV_OK && std::isfinite(value.fCurValue)) {
      settings[key == std::string("ExposureTime") ? "exposure_us" : "gain"] = value.fCurValue;
    }
  }
  for (const auto & key : {"ExposureAuto", "GainAuto"}) {
    MVCC_ENUMVALUE value{};
    if (MV_CC_GetEnumValue(handle_, key, &value) == MV_OK) {
      settings[key == std::string("ExposureAuto") ? "exposure_auto_mode" : "gain_auto_mode"] =
        value.nCurValue;
    }
  }
  settings["readback_host_steady_ns"] = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  std::lock_guard<std::mutex> lock(settings_mutex_);
  settings_ = std::move(settings);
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
    auto last_frame = last_settings_read;
    unsigned int consecutive_no_data = 0;

    while (!capture_quit_) {
      std::this_thread::sleep_for(1ms);
      if (capture_quit_) break;

      unsigned int nMsec = 100;

      ++capture_attempts_;
      const auto get_start = std::chrono::steady_clock::now();
      auto ret = MV_CC_GetImageBuffer(handle_, &raw, nMsec);
      const auto get_return = std::chrono::steady_clock::now();
      if (ret != MV_OK) {
        const bool stopping = capture_quit_ || daemon_quit_;
        if (stopping) {
          ++capture_stop_wakeups_;
        } else {
          ++capture_failures_;
          // A short acquisition gap should not restart the calibration preview.
          if (static_cast<unsigned int>(ret) == MV_E_NODATA &&
              get_return - last_frame < no_frame_reconnect_after_) {
            ++consecutive_no_data;
            continue;
          }
        }
        tools::logger()->warn("MV_CC_GetImageBuffer ended: {:#x}, stop_requested={}", ret, stopping);
        break;
      }

      if (consecutive_no_data != 0) {
        tools::logger()->info("HikRobot resumed after {} empty reads", consecutive_no_data);
        consecutive_no_data = 0;
      }
      last_frame = get_return;
      ++captured_frames_;
      capture_frame_inflight_ = true;
      auto release_buffer = [&]() {
        ++sdk_buffer_release_attempts_;
        sdk_buffer_release_inflight_ = true;
        const auto free_result = MV_CC_FreeImageBuffer(handle_, &raw);
        sdk_buffer_release_inflight_ = false;
        if (free_result == MV_OK) {
          ++sdk_buffer_returned_frames_;
        } else {
          ++sdk_buffer_release_failures_;
          sdk_buffer_last_release_error_ = free_result;
        }
        return free_result;
      };
      ScopeExit buffer_guard(release_buffer);

      bool conversion_attempted = false;
      bool conversion_succeeded = false;
      bool stop_after_frame = false;
      try {
        auto timestamp = get_return;
        const auto & frame_info = raw.stFrameInfo;
        cv::Mat img(cv::Size(frame_info.nWidth, frame_info.nHeight), CV_8U, raw.pBufAddr);
        const auto pixel_type = frame_info.enPixelType;
        cv::Mat dst_image;
        static const std::unordered_map<MvGvspPixelType, cv::ColorConversionCodes> type_map = {
          {PixelType_Gvsp_BayerGR8, cv::COLOR_BayerGR2RGB},
          {PixelType_Gvsp_BayerRG8, cv::COLOR_BayerRG2RGB},
          {PixelType_Gvsp_BayerGB8, cv::COLOR_BayerGB2RGB},
          {PixelType_Gvsp_BayerBG8, cv::COLOR_BayerBG2RGB}};
        const auto conversion_start = std::chrono::steady_clock::now();
        conversion_attempted = true;
        cv::cvtColor(img, dst_image, type_map.at(pixel_type));
        const auto conversion_end = std::chrono::steady_clock::now();
        conversion_succeeded = true;
        ++converted_frames_;
        capture_frame_inflight_ = false;
        converted_delivery_inflight_ = true;

        if (timestamp - last_settings_read >= 1s) {
          read_settings();
          last_settings_read = timestamp;
        }
        const auto received_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          timestamp.time_since_epoch()).count();
        const auto device_timestamp =
          (static_cast<std::uint64_t>(frame_info.nDevTimeStampHigh) << 32) |
          static_cast<std::uint64_t>(frame_info.nDevTimeStampLow);
        auto status = diagnostics();
        const auto enqueue_attempt = std::chrono::steady_clock::now();
        const auto enqueue_attempt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          enqueue_attempt.time_since_epoch()).count();
        nlohmann::json metadata = {
          {"camera_frame_number", static_cast<std::uint32_t>(frame_info.nFrameNum)},
          {"camera_frame_number_width_bits", 32},
          {"camera_frame_number_semantics", "sdk_raw_counter_wrap_and_reset_behavior_unverified"},
          {"device_timestamp_raw", device_timestamp}, {"device_timestamp_unit", nullptr},
          {"device_timestamp_semantics", "sdk_raw_ticks_or_units_unverified"},
          {"sdk_host_timestamp_raw", frame_info.nHostTimeStamp},
          {"sdk_get_image_buffer_start_steady_ns",
           std::chrono::duration_cast<std::chrono::nanoseconds>(get_start.time_since_epoch()).count()},
          {"sdk_get_image_buffer_return_steady_ns", received_ns},
          {"host_receive_steady_ns", received_ns}, {"capture_time_steady_ns", nullptr},
          {"camera_conversion_start_steady_ns",
           std::chrono::duration_cast<std::chrono::nanoseconds>(conversion_start.time_since_epoch()).count()},
          {"camera_conversion_end_steady_ns",
           std::chrono::duration_cast<std::chrono::nanoseconds>(conversion_end.time_since_epoch()).count()},
          {"camera_queue_enqueue_steady_ns", enqueue_attempt_ns},
          {"camera_queue_enqueue_attempt_steady_ns", enqueue_attempt_ns},
          {"clock_alignment", "unavailable_device_and_sdk_timestamps_not_aligned_to_host_steady"},
          {"actual_settings", status["actual_settings"]}};
        queue_.push({std::move(dst_image), timestamp, std::move(metadata)});
        ++queue_pushed_frames_;
        converted_delivery_inflight_ = false;
      } catch (const std::exception & error) {
        if (conversion_succeeded) {
          ++converted_delivery_failures_;
          converted_delivery_inflight_ = false;
        } else if (conversion_attempted) {
          ++conversion_failures_;
          capture_frame_inflight_ = false;
        } else {
          ++capture_frame_processing_failures_;
          capture_frame_inflight_ = false;
        }
        tools::logger()->warn("HikRobot frame processing failed: {}", error.what());
        stop_after_frame = true;
      } catch (...) {
        if (conversion_succeeded) {
          ++converted_delivery_failures_;
          converted_delivery_inflight_ = false;
        } else if (conversion_attempted) {
          ++conversion_failures_;
          capture_frame_inflight_ = false;
        } else {
          ++capture_frame_processing_failures_;
          capture_frame_inflight_ = false;
        }
        tools::logger()->warn("HikRobot frame processing failed: unknown error");
        stop_after_frame = true;
      }

      ret = buffer_guard.run();
      if (ret != MV_OK) {
        tools::logger()->warn("MV_CC_FreeImageBuffer failed: {:#x}", ret);
        stop_after_frame = true;
      }
      if (stop_after_frame) break;
    }

    capturing_ = false;
    tools::logger()->info("HikRobot's capture thread stopped.");
  }};
}

void HikRobot::capture_stop()
{
  capture_quit_ = true;
  const auto join_start = std::chrono::steady_clock::now();
  const auto thread_id = std::hash<std::thread::id>{}(std::this_thread::get_id());
  tools::logger()->info("[camera.shutdown] enter stage=capture_thread_join thread_id_hash={}", thread_id);
  if (capture_thread_.joinable()) capture_thread_.join();
  tools::logger()->info("[camera.shutdown] complete stage=capture_thread_join duration_ms={} thread_id_hash={}",
                        std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - join_start).count(), thread_id);

  if (!handle_) {
    capturing_ = false;
    return;
  }

  unsigned int ret;

  if (grabbing_) {
    const auto stage_start = std::chrono::steady_clock::now();
    tools::logger()->info("[camera.shutdown] enter stage=sdk_stop_grabbing thread_id_hash={}", thread_id);
    ret = MV_CC_StopGrabbing(handle_);
    if (ret == MV_OK)
      grabbing_ = false;
    else
      tools::logger()->warn("MV_CC_StopGrabbing failed: {:#x}", ret);
    tools::logger()->info("[camera.shutdown] complete stage=sdk_stop_grabbing duration_ms={} result={:#x} thread_id_hash={}",
                          std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - stage_start).count(), ret, thread_id);
  }

  if (device_open_) {
    const auto stage_start = std::chrono::steady_clock::now();
    tools::logger()->info("[camera.shutdown] enter stage=sdk_close_device thread_id_hash={}", thread_id);
    ret = MV_CC_CloseDevice(handle_);
    if (ret == MV_OK)
      device_open_ = false;
    else
      tools::logger()->warn("MV_CC_CloseDevice failed: {:#x}", ret);
    tools::logger()->info("[camera.shutdown] complete stage=sdk_close_device duration_ms={} result={:#x} thread_id_hash={}",
                          std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - stage_start).count(), ret, thread_id);
  }

  const auto stage_start = std::chrono::steady_clock::now();
  tools::logger()->info("[camera.shutdown] enter stage=sdk_destroy_handle thread_id_hash={}", thread_id);
  ret = MV_CC_DestroyHandle(handle_);
  if (ret == MV_OK) {
    handle_ = nullptr;
    device_open_ = false;
    grabbing_ = false;
  } else {
    tools::logger()->warn("MV_CC_DestroyHandle failed: {:#x}", ret);
  }
  tools::logger()->info("[camera.shutdown] complete stage=sdk_destroy_handle duration_ms={} result={:#x} thread_id_hash={}",
                        std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - stage_start).count(), ret, thread_id);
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
