#ifndef IO__HIKROBOT_HPP
#define IO__HIKROBOT_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>

#include "MvCameraControl.h"
#include "io/camera.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
class HikRobot : public CameraBase
{
public:
  HikRobot(
    double exposure_ms, double gain, const std::string & vid_pid,
    std::chrono::milliseconds no_frame_reconnect_after = std::chrono::milliseconds::zero());
  ~HikRobot() override;
  void stop() override;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;
  bool read_for(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, nlohmann::json & metadata,
    std::chrono::milliseconds timeout) override;
  nlohmann::json diagnostics() const override;

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    nlohmann::json metadata;
  };

  double exposure_us_;
  double gain_;
  std::chrono::milliseconds no_frame_reconnect_after_;

  std::thread daemon_thread_;
  std::atomic<bool> daemon_quit_;

  void * handle_{nullptr};
  bool device_open_{false};
  bool grabbing_{false};
  std::thread capture_thread_;
  std::atomic<bool> capturing_{false};
  std::atomic<bool> capture_quit_{false};
  std::atomic<std::uint64_t> capture_attempts_{0}, captured_frames_{0}, capture_failures_{0};
  std::atomic<std::uint64_t> capture_stop_wakeups_{0};
  std::atomic<std::uint64_t> sdk_buffer_release_attempts_{0}, sdk_buffer_returned_frames_{0};
  std::atomic<std::uint64_t> sdk_buffer_release_failures_{0}, sdk_buffer_unreturned_at_shutdown_{0};
  std::atomic<std::uint32_t> sdk_buffer_last_release_error_{0};
  std::atomic<bool> sdk_buffer_release_inflight_{false}, camera_stop_complete_{false};
  std::atomic<std::uint64_t> queue_dropped_frames_{0}, delivered_frames_{0}, conversion_failures_{0};
  std::atomic<std::uint64_t> converted_frames_{0}, queue_pushed_frames_{0}, shutdown_pending_frames_{0};
  std::atomic<std::uint64_t> capture_frame_processing_failures_{0};
  std::atomic<std::uint64_t> converted_delivery_failures_{0};
  std::atomic<bool> capture_frame_inflight_{false}, converted_delivery_inflight_{false};
  mutable std::mutex settings_mutex_;
  nlohmann::json settings_ = {
    {"exposure_us", nullptr}, {"gain", nullptr}, {"exposure_auto_mode", nullptr},
    {"gain_auto_mode", nullptr}, {"readback_host_steady_ns", nullptr}};
  tools::ThreadSafeQueue<CameraData, true> queue_;

  int vid_, pid_;

  void capture_start();
  void capture_stop();
  void read_settings();

  void set_float_value(const std::string & name, double value);
  void set_enum_value(const std::string & name, unsigned int value);

  void set_vid_pid(const std::string & vid_pid);
  void reset_usb() const;
};

}  // namespace io

#endif  // IO__HIKROBOT_HPP
