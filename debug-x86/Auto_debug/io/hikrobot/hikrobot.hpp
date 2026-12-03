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
  HikRobot(double exposure_ms, double gain, const std::string & vid_pid);
  ~HikRobot() override;
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;
  bool read_for(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, nlohmann::json & metadata,
    std::chrono::milliseconds timeout) override;
  nlohmann::json diagnostics() const override;

  // --- Auto_debug control surface (exposure / gain / frame rate only) ---
  bool is_open() const { return device_open_ && grabbing_; }
  nlohmann::json settings() const;
  nlohmann::json info() const;
  nlohmann::json float_range(const std::string & name) const;
  bool set_exposure_us(double exposure_us);
  bool set_gain_db(double gain_db);
  bool set_frame_rate(double fps);
  bool lock_white_balance();

private:
  struct CameraData
  {
    cv::Mat img;
    std::chrono::steady_clock::time_point timestamp;
    nlohmann::json metadata;
  };

  double exposure_us_;
  double gain_;

  std::thread daemon_thread_;
  std::atomic<bool> daemon_quit_;

  void * handle_{nullptr};
  bool device_open_{false};
  bool grabbing_{false};
  std::thread capture_thread_;
  std::atomic<bool> capturing_{false};
  std::atomic<bool> capture_quit_{false};
  std::atomic<std::uint64_t> capture_attempts_{0}, captured_frames_{0}, capture_failures_{0};
  std::atomic<std::uint64_t> queue_dropped_frames_{0}, delivered_frames_{0}, conversion_failures_{0};
  mutable std::mutex settings_mutex_;
  nlohmann::json settings_ = {
    {"exposure_us", nullptr}, {"gain", nullptr}, {"exposure_auto_mode", nullptr},
    {"gain_auto_mode", nullptr}, {"readback_host_steady_ns", nullptr}};
  tools::ThreadSafeQueue<CameraData> queue_;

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
