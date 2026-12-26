#ifndef IO__CAMERA_HPP
#define IO__CAMERA_HPP

#include <chrono>
#include <memory>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>

namespace io
{
class CameraBase
{
public:
  virtual ~CameraBase() = default;
  virtual void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) = 0;
  virtual void stop() {}
  virtual bool read_for(
    cv::Mat &, std::chrono::steady_clock::time_point &, nlohmann::json &,
    std::chrono::milliseconds)
  {
    throw std::runtime_error("This camera backend does not support timed reads and frame metadata");
  }
  virtual nlohmann::json diagnostics() const { return {{"available", false}}; }
};

class Camera
{
public:
  explicit Camera(
    const std::string & config_path,
    std::chrono::milliseconds no_frame_reconnect_after = std::chrono::milliseconds::zero());
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp);
  bool read_for(
    cv::Mat & img, std::chrono::steady_clock::time_point & timestamp, nlohmann::json & metadata,
    std::chrono::milliseconds timeout = std::chrono::milliseconds(100));
  nlohmann::json diagnostics() const;
  void stop();

private:
  std::unique_ptr<CameraBase> camera_;
};

}  // namespace io

#endif  // IO__CAMERA_HPP
