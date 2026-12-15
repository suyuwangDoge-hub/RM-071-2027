#ifndef AUTO_AIM__MT_DETECTOR_HPP
#define AUTO_AIM__MT_DETECTOR_HPP

#include <chrono>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <tuple>
#include <vector>

#include "tasks/auto_aim/yolos/yolov5.hpp"
#include "tools/logger.hpp"

namespace auto_aim
{
namespace multithread
{

class AsyncInferenceRequest
{
public:
  virtual ~AsyncInferenceRequest() = default;
  virtual void set_input(const cv::Mat & input) = 0;
  virtual void start_async() = 0;
  virtual bool wait_for(std::chrono::milliseconds timeout) = 0;
  virtual void wait() = 0;
  virtual void cancel() = 0;
  virtual cv::Mat output() = 0;
};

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

  MultiThreadDetector(const std::string & config_path, bool debug = false,
                      unsigned request_count = 1);
  MultiThreadDetector(std::unique_ptr<AsyncInferenceRequest> request,
                      std::unique_ptr<YOLOBase> yolo);
  MultiThreadDetector(std::vector<std::unique_ptr<AsyncInferenceRequest>> requests,
                      std::unique_ptr<YOLOBase> yolo);
  ~MultiThreadDetector();

  void shutdown();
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
  std::unique_ptr<ov::Core> core_;
  ov::CompiledModel compiled_model_;
  std::string device_;
  YOLO yolo_;

  struct PendingFrame
  {
    cv::Mat image, input;
    std::chrono::steady_clock::time_point timestamp, push_received, clone_start, clone_end,
      published, dequeued, preprocess_start, preprocess_end, input_setup_start,
      input_setup_complete, submitted, async_start_call_start, async_start_return,
      wait_complete, postprocess_start, postprocess_end, result_ready;
    std::uint64_t frame_id = 0;
    nlohmann::json camera_metadata;
    double scale = 1;
  };
  struct RequestSlot
  {
    enum class State { idle, running, completed, error_draining };
    // Request and both images stay in this slot until wait proves it has stopped.
    std::unique_ptr<AsyncInferenceRequest> request;
    std::optional<PendingFrame> active;
    State state = State::idle;
    bool start_counted = false;
    bool wait_error_seen = false;
  };
  std::atomic<bool> diagnostics_enabled_{false};
  std::atomic<std::uint64_t> push_attempts_{0}, accepted_{0}, pending_replaced_{0},
    empty_rejected_{0}, invalid_type_rejected_{0}, clone_failures_{0}, stopped_rejected_{0},
    preprocess_failures_{0}, request_setup_failures_{0}, inference_start_attempts_{0},
    inference_started_{0}, inference_start_failures_{0}, inference_completed_{0},
    inference_failures_{0}, postprocess_failures_{0}, processed_{0},
    stop_pending_unprocessed_{0}, stop_active_unprocessed_{0},
    stop_completed_unprocessed_{0}, stale_result_dropped_{0},
    observed_out_of_order_{0}, wait_exceptions_{0},
    stop_unresolved_requests_{0}, stop_unresolved_started_{0},
    stop_cancelled_started_{0}, legacy_frame_id_{0};
  std::vector<std::unique_ptr<RequestSlot>> slots_;
  mutable std::mutex consumer_mutex_;
  std::mutex shutdown_mutex_;
  mutable std::mutex pending_mutex_;
  std::condition_variable pending_ready_;
  std::optional<PendingFrame> pending_;
  std::optional<std::chrono::steady_clock::time_point> last_delivered_timestamp_;
  std::uint64_t last_delivered_frame_id_ = 0;
  bool stopping_ = false;
  bool shutdown_complete_ = false;

  DebugFrame complete(PendingFrame & packet, AsyncInferenceRequest & request,
                      std::size_t slot_index);
  bool start_pending(RequestSlot & slot);
  void poll_requests();
  void discard_stale_completed();
  void clear_slot(RequestSlot & slot);
  DebugFrame blocking_read();
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM__MT_DETECTOR_HPP
