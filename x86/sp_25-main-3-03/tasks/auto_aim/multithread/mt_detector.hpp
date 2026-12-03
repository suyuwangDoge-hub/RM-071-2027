#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <atomic>
#include <cstdint>
#include <optional>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <tuple>

#include "tasks/auto_aim/yolos/yolov5.hpp"
#include "tools/logger.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
namespace multithread
{

class MultiThreadDetector
{
public:
  struct DebugFrame
  {
    cv::Mat image;
    std::list<Armor> armors;
    std::chrono::steady_clock::time_point timestamp;
    std::uint64_t frame_id = 0;
    nlohmann::json camera_metadata, detector_diagnostics;
  };

  MultiThreadDetector(const std::string & config_path, bool debug = false);
  ~MultiThreadDetector();

  void set_diagnostics(bool enabled);
  nlohmann::json diagnostics() const;
  bool push_frame(cv::Mat img, std::chrono::steady_clock::time_point timestamp,
                  std::uint64_t frame_id, nlohmann::json camera_metadata);
  bool read_frame(DebugFrame & frame,
                  std::chrono::milliseconds timeout = std::chrono::milliseconds(100));

  void push(cv::Mat img, std::chrono::steady_clock::time_point t);

  std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> pop();  //暂时不支持yolov8

  std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point> debug_pop();

private:
  ov::Core core_;
  ov::CompiledModel compiled_model_;
  std::string device_;
  YOLO yolo_;

  struct PendingFrame
  {
    cv::Mat image, input;
    ov::InferRequest request;
    std::chrono::steady_clock::time_point timestamp, preprocess_start, submitted,
      async_start_return, dequeued;
    std::uint64_t frame_id = 0;
    nlohmann::json camera_metadata;
    double scale = 1;
  };
  std::atomic<bool> diagnostics_enabled_{false};
  std::atomic<std::uint64_t> push_attempts_{0}, accepted_{0}, queue_dropped_{0},
    empty_rejected_{0}, processed_{0}, legacy_frame_id_{0};
  tools::ThreadSafeQueue<PendingFrame> queue_{16, [this] { ++queue_dropped_; }};
  std::optional<PendingFrame> active_;

  DebugFrame complete(PendingFrame & packet,
                      std::chrono::steady_clock::time_point wait_complete);
  DebugFrame blocking_read();
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
