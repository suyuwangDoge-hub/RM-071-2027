#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "tasks/auto_aim/inference_device.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

namespace
{
class FakeInferenceRequest final : public auto_aim::multithread::AsyncInferenceRequest
{
public:
  explicit FakeInferenceRequest(bool throw_on_wait = false) : output_(1, 1, CV_32F, cv::Scalar::all(0))
  {
    throw_on_wait_ = throw_on_wait;
  }

  void set_input(const cv::Mat & input) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    input_data_ = input.data;
  }

  void start_async() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++started_;
    completed_ = auto_complete_;
    cv_.notify_all();
  }

  bool wait_for(std::chrono::milliseconds timeout) override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (timeout > std::chrono::milliseconds::zero()) {
      shutdown_wait_entered_ = true;
      cv_.notify_all();
    }
    if (throw_on_wait_) {
      throw_on_wait_ = false;
      throw std::runtime_error("fake wait failure");
    }
    return cv_.wait_for(lock, timeout, [this] { return completed_; });
  }

  void wait() override
  {
    std::unique_lock<std::mutex> lock(mutex_);
    shutdown_wait_entered_ = true;
    cv_.notify_all();
    cv_.wait(lock, [this] { return completed_; });
  }

  void cancel() override {}

  cv::Mat output() override { return output_; }

  bool wait_started(int count, std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [this, count] { return started_ >= count; });
  }

  bool wait_for_shutdown(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [this] { return shutdown_wait_entered_; });
  }

  unsigned char input_pixel() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return input_data_ ? input_data_[0] : 0;
  }

  void complete()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    completed_ = true;
    cv_.notify_all();
  }

  void set_auto_complete()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto_complete_ = true;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  cv::Mat output_;
  const unsigned char * input_data_ = nullptr;
  int started_ = 0;
  bool auto_complete_ = false;
  bool completed_ = false;
  bool shutdown_wait_entered_ = false;
  bool throw_on_wait_ = false;
};

class FakeYolo final : public auto_aim::YOLOBase
{
public:
  std::list<auto_aim::Armor> detect(const cv::Mat &, int) override { return {}; }
  std::list<auto_aim::Armor> postprocess(double, cv::Mat &, const cv::Mat &, int) override { return {}; }
};

void run_mock_state_machine_test()
{
  using auto_aim::multithread::MultiThreadDetector;
  auto fake = std::make_unique<FakeInferenceRequest>();
  auto * gate = fake.get();
  MultiThreadDetector detector(std::move(fake), std::make_unique<FakeYolo>());

  cv::Mat active_source(120, 160, CV_8UC3, cv::Scalar(33, 33, 33));
  assert(detector.push_frame(active_source, std::chrono::steady_clock::now(), 1000, nullptr));
  active_source.setTo(cv::Scalar(210, 210, 210));

  MultiThreadDetector::DebugFrame active_result;
  std::atomic<bool> active_read_ok{false};
  std::thread active_reader([&] { active_read_ok = detector.read_frame(active_result, 30s); });
  assert(gate->wait_started(1, 10s));

  cv::Mat producer_source(120, 160, CV_8UC3, cv::Scalar(70, 70, 70));
  for (int i = 0; i < 500; ++i) {
    producer_source.setTo(cv::Scalar(i % 255, i % 255, i % 255));
    assert(detector.push_frame(producer_source, std::chrono::steady_clock::now(),
                               static_cast<std::uint64_t>(1001 + i), nullptr));
  }
  assert(gate->input_pixel() == 33);
  gate->set_auto_complete();
  gate->complete();
  active_reader.join();
  assert(active_read_ok && active_result.frame_id == 1000);
  assert(active_result.image.at<cv::Vec3b>(0, 0)[0] == 33);

  MultiThreadDetector::DebugFrame newest_result;
  assert(detector.read_frame(newest_result, 30s));
  assert(newest_result.frame_id == 1500);
  assert(newest_result.image.at<cv::Vec3b>(0, 0)[0] == 244);
  const auto stress_stats = detector.diagnostics();
  assert(stress_stats.at("pending_replaced_frames") == 499);
  assert(stress_stats.at("inference_started_frames") == 2);
  assert(stress_stats.at("processed_frames") == 2);
  assert(stress_stats.at("slot_unaccounted_frames") == 0);
  detector.shutdown();

  // A throwing poll does not prove the backend released its zero-copy input.
  {
    auto failed_request = std::make_unique<FakeInferenceRequest>(true);
    auto * failed_gate = failed_request.get();
    MultiThreadDetector failed(std::move(failed_request), std::make_unique<FakeYolo>());
    assert(failed.push_frame(cv::Mat(120, 160, CV_8UC3, cv::Scalar(44, 44, 44)),
                             std::chrono::steady_clock::now(), 2000, nullptr));
    MultiThreadDetector::DebugFrame frame;
    assert(!failed.read_frame(frame, 10ms));
    const auto failed_stats = failed.diagnostics();
    assert(failed_stats.at("active_frame").get<bool>());
    assert(failed_stats.at("inference_inflight").get<bool>());
    assert(failed_stats.at("request_wait_exceptions") == 1);
    assert(failed_stats.at("inference_failed_frames") == 0);
    assert(failed_gate->input_pixel() == 44);
    std::thread stopper([&] { failed.shutdown(); });
    assert(failed_gate->wait_for_shutdown(2s));
    assert(failed_gate->input_pixel() == 44);
    failed_gate->complete();
    stopper.join();
    assert(failed.diagnostics().at("inference_failed_frames") == 1);
    assert(failed.diagnostics().at("inference_unaccounted_frames") == 0);
    assert(failed.diagnostics().at("shutdown_complete").get<bool>());
  }

  // Repeat stop while one active request and one pending frame are owned.
  for (int cycle = 0; cycle < 16; ++cycle) {
    auto blocked = std::make_unique<FakeInferenceRequest>();
    auto * blocked_gate = blocked.get();
    MultiThreadDetector stopping(std::move(blocked), std::make_unique<FakeYolo>());
    const auto active_value = static_cast<unsigned char>(50 + cycle);
    assert(stopping.push_frame(cv::Mat(120, 160, CV_8UC3,
                                      cv::Scalar(active_value, active_value, active_value)),
                               std::chrono::steady_clock::now(), 3000 + cycle, nullptr));
    MultiThreadDetector::DebugFrame frame;
    assert(!stopping.read_frame(frame, 1ms));
    assert(blocked_gate->wait_started(1, 2s));
    assert(stopping.push_frame(cv::Mat(120, 160, CV_8UC3, cv::Scalar(80, 80, 80)),
                               std::chrono::steady_clock::now(), 4000 + cycle, nullptr));

    std::thread stopper([&] { stopping.shutdown(); });
    assert(blocked_gate->wait_for_shutdown(2s));
    assert(blocked_gate->input_pixel() == active_value);
    assert(!stopping.push_frame(cv::Mat(120, 160, CV_8UC3, cv::Scalar(90, 90, 90)),
                                std::chrono::steady_clock::now(), 5000 + cycle, nullptr));
    blocked_gate->complete();
    stopper.join();

    const auto stop_stats = stopping.diagnostics();
    assert(stop_stats.at("stop_pending_unprocessed_frames") == 1);
    assert(stop_stats.at("stop_active_unprocessed_frames") == 1);
    assert(stop_stats.at("stop_completed_unprocessed_frames") == 1);
    assert(stop_stats.at("active_frame").get<bool>() == false);
    assert(stop_stats.at("pending_depth") == 0);
    assert(stop_stats.at("slot_unaccounted_frames") == 0);
    assert(stop_stats.at("inference_unaccounted_frames") == 0);
    assert(stop_stats.at("completion_unaccounted_frames") == 0);
    stopping.shutdown();
  }
}

void run_two_request_state_machine_test()
{
  using auto_aim::multithread::AsyncInferenceRequest;
  using auto_aim::multithread::MultiThreadDetector;
  {
    auto first = std::make_unique<FakeInferenceRequest>();
    auto second = std::make_unique<FakeInferenceRequest>();
    auto * first_gate = first.get();
    auto * second_gate = second.get();
    std::vector<std::unique_ptr<AsyncInferenceRequest>> requests;
    requests.push_back(std::move(first));
    requests.push_back(std::move(second));
    MultiThreadDetector detector(std::move(requests), std::make_unique<FakeYolo>());
    const auto t = std::chrono::steady_clock::now() - 2ms;
    cv::Mat first_source(120, 160, CV_8UC3, cv::Scalar(11, 11, 11));
    assert(detector.push_frame(first_source, t, 1, {{"camera_frame_number", 1}}));
    MultiThreadDetector::DebugFrame delivered;
    std::atomic<bool> read_ok{false};
    std::thread reader([&] { read_ok = detector.read_frame(delivered, 5s); });
    assert(first_gate->wait_started(1, 2s));
    first_source.setTo(cv::Scalar(99, 99, 99));
    cv::Mat second_source(120, 160, CV_8UC3, cv::Scalar(22, 22, 22));
    assert(detector.push_frame(second_source, t + 1ms, 2, {{"camera_frame_number", 2}}));
    assert(second_gate->wait_started(1, 2s));
    second_source.setTo(cv::Scalar(99, 99, 99));
    assert(first_gate->input_pixel() == 11 && second_gate->input_pixel() == 22);

    // Newer inference finishes first. Deliver it without waiting for the old one.
    second_gate->complete();
    reader.join();
    assert(read_ok && delivered.frame_id == 2 && delivered.timestamp == t + 1ms);
    assert(delivered.image.at<cv::Vec3b>(0, 0)[0] == 22);
    assert(first_gate->input_pixel() == 11);
    first_gate->complete();
    MultiThreadDetector::DebugFrame late;
    assert(!detector.read_frame(late, 20ms));
    const auto stats = detector.diagnostics();
    assert(stats.at("infer_request_count") == 2);
    assert(stats.at("inference_started_frames") == 2);
    assert(stats.at("inference_completed_frames") == 2);
    assert(stats.at("processed_frames") == 1);
    assert(stats.at("late_result_dropped_frames") == 1);
    assert(stats.at("inference_unaccounted_frames") == 0);
    assert(stats.at("completion_unaccounted_frames") == 0);
    detector.shutdown();
  }

  // Stop with both requests active and one latest pending frame.
  {
    auto first = std::make_unique<FakeInferenceRequest>();
    auto second = std::make_unique<FakeInferenceRequest>();
    auto * first_gate = first.get();
    auto * second_gate = second.get();
    std::vector<std::unique_ptr<AsyncInferenceRequest>> requests;
    requests.push_back(std::move(first));
    requests.push_back(std::move(second));
    MultiThreadDetector detector(std::move(requests), std::make_unique<FakeYolo>());
    MultiThreadDetector::DebugFrame result;
    assert(detector.push_frame(cv::Mat(120, 160, CV_8UC3, cv::Scalar(31, 31, 31)),
                               std::chrono::steady_clock::now(), 31, nullptr));
    std::atomic<bool> read_ok{false};
    std::thread reader([&] { read_ok = detector.read_frame(result, 5s); });
    assert(first_gate->wait_started(1, 2s));
    assert(detector.push_frame(cv::Mat(120, 160, CV_8UC3, cv::Scalar(32, 32, 32)),
                               std::chrono::steady_clock::now(), 32, nullptr));
    assert(second_gate->wait_started(1, 2s));
    assert(detector.push_frame(cv::Mat(120, 160, CV_8UC3, cv::Scalar(33, 33, 33)),
                               std::chrono::steady_clock::now(), 33, nullptr));
    std::thread stopper([&] { detector.shutdown(); });
    assert(first_gate->wait_for_shutdown(2s));
    assert(first_gate->input_pixel() == 31 && second_gate->input_pixel() == 32);
    first_gate->complete();
    second_gate->complete();
    stopper.join();
    reader.join();
    assert(!read_ok);
    const auto stats = detector.diagnostics();
    assert(stats.at("stop_pending_unprocessed_frames") == 1);
    assert(stats.at("stop_active_unprocessed_frames") == 2);
    assert(stats.at("stop_completed_unprocessed_frames") == 2);
    assert(stats.at("inference_started_frames") == 2);
    assert(stats.at("inference_completed_frames") == 2);
    assert(stats.at("processed_frames") == 0);
    assert(stats.at("slot_unaccounted_frames") == 0);
    assert(stats.at("inference_unaccounted_frames") == 0);
    assert(stats.at("completion_unaccounted_frames") == 0);
    assert(stats.at("shutdown_complete").get<bool>());
  }
}
void test_device_selection()
{
  using auto_aim::initialize_inference;
  std::vector<std::string> attempts;
  auto init = [&](const std::string & device) {
    attempts.push_back(device);
    if (device == "NPU") OPENVINO_THROW("test: no NPU");
  };
  assert(initialize_inference("NPU", true, init) == "CPU");
  assert((attempts == std::vector<std::string>{"NPU", "CPU"}));
  attempts.clear();
  assert(initialize_inference("CPU", true, init) == "CPU");
  assert((attempts == std::vector<std::string>{"CPU"}));
  attempts.clear();
  try {
    initialize_inference("NPU", false, init);
    assert(false);
  } catch (const ov::Exception &) {
    assert((attempts == std::vector<std::string>{"NPU"}));
  }
  assert(initialize_inference("NPU", true, [](const std::string &) {}) == "NPU");
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 1 && std::string(argv[1]) == "--mock") {
    test_device_selection();
    run_mock_state_machine_test();
    run_two_request_state_machine_test();
    std::cout << "Fake inference pending/active C1/C2 state machines PASS\n";
    return 0;
  }

  int full = 0;
  tools::ThreadSafeQueue<int> queue(1, [&] { ++full; });
  assert(queue.try_push(7));
  assert(!queue.try_push(8));
  assert(full == 1 && queue.pop() == 7);
  int dropped_oldest = 0;
  tools::ThreadSafeQueue<int, true> latest(1, [&] { ++dropped_oldest; });
  assert(latest.try_push(3) && latest.try_push(4));
  assert(dropped_oldest == 1 && latest.size() == 1 && latest.pop() == 4);

  const std::string config = argc > 1 ? argv[1] : "configs/standard4_T75.yaml";
  auto_aim::multithread::MultiThreadDetector detector(config, false);
  detector.set_diagnostics(true);
  auto_aim::multithread::MultiThreadDetector::DebugFrame frame;
  const auto empty_begin = std::chrono::steady_clock::now();
  assert(!detector.read_frame(frame, 20ms));
  assert(std::chrono::steady_clock::now() - empty_begin < 1s);

  cv::Mat source(720, 1280, CV_8UC3, cv::Scalar(40, 40, 40));
  const auto old_timestamp = std::chrono::steady_clock::now();
  const nlohmann::json old_metadata = {
    {"camera_frame_number", 47}, {"device_timestamp_raw", 918273645ULL},
    {"host_receive_steady_ns", 123456789}, {"test_tag", "same-frame"}};
  assert(detector.push_frame(source, old_timestamp, 123, old_metadata));
  source.setTo(cv::Scalar(200, 200, 200));
  cv::Mat newest_source(720, 1280, CV_8UC3, cv::Scalar(60, 60, 60));
  const auto timestamp = std::chrono::steady_clock::now();
  const nlohmann::json metadata = {
    {"camera_frame_number", 48}, {"device_timestamp_raw", 918273646ULL},
    {"host_receive_steady_ns", 223456789}, {"test_tag", "latest-frame"}};
  assert(detector.push_frame(newest_source, timestamp, 124, metadata));
  newest_source.setTo(cv::Scalar(220, 220, 220));
  std::vector<cv::Mat> memory_pressure;
  for (int i = 0; i < 8; ++i)
    memory_pressure.emplace_back(640, 640, CV_8UC3, cv::Scalar(i, i, i));

  const auto deadline = std::chrono::steady_clock::now() + 30s;
  bool ready = false;
  while (!ready && std::chrono::steady_clock::now() < deadline)
    ready = detector.read_frame(frame, 100ms);
  assert(ready);
  assert(frame.frame_id == 124 && frame.timestamp == timestamp);
  assert(frame.camera_metadata == metadata);
  assert(frame.image.size() == newest_source.size() && frame.image.data != newest_source.data);
  assert(cv::norm(frame.image, cv::Mat(frame.image.size(), CV_8UC3, cv::Scalar(60,60,60)),
                  cv::NORM_INF) == 0);

  const auto & d = frame.detector_diagnostics;
  assert(d.is_object() && d.at("frame_id") == 124);
  assert(d.at("timing_ms").at("inference").is_null());
  assert(d.at("timing_schema_version") == 3);
  assert(d.at("timing_ms").at("async_submission_to_wait_completion").get<double>() >= 0);
  assert(d.at("timing_ms").at("pending_wait").get<double>() >= 0);
  assert(d.at("timing_ms").at("image_clone").get<double>() >= 0);
  assert(d.at("timing_ms").at("input_tensor_setup").get<double>() >= 0);
  assert(d.at("timing_ms").at("start_async_call").get<double>() >= 0);
  assert(d.at("timing_ms").at("runtime_wait_after_start_return").get<double>() >= 0);
  assert(d.at("network_output_shape").is_array());
  assert(d.at("host_receive_steady_ns") <= d.at("pending_enqueue_steady_ns"));
  assert(d.at("push_received_steady_ns") <= d.at("image_clone_start_steady_ns"));
  assert(d.at("image_clone_start_steady_ns") <= d.at("image_clone_end_steady_ns"));
  assert(d.at("image_clone_end_steady_ns") <= d.at("pending_enqueue_steady_ns"));
  assert(d.at("pending_enqueue_steady_ns") <= d.at("pending_dequeue_steady_ns"));
  assert(d.at("pending_dequeue_steady_ns") <= d.at("preprocess_start_steady_ns"));
  assert(d.at("preprocess_start_steady_ns") <= d.at("preprocess_end_steady_ns"));
  assert(d.at("preprocess_end_steady_ns") <= d.at("request_input_setup_complete_steady_ns"));
  assert(d.at("request_input_setup_complete_steady_ns") <= d.at("inference_start_steady_ns"));
  assert(d.at("inference_start_steady_ns") == d.at("start_async_call_start_steady_ns"));
  assert(d.at("start_async_call_start_steady_ns") <= d.at("async_start_return_steady_ns"));
  assert(d.at("async_start_return_steady_ns") <= d.at("inference_complete_steady_ns"));
  assert(d.at("inference_complete_steady_ns") <= d.at("postprocess_start_steady_ns"));
  assert(d.at("postprocess_start_steady_ns") <= d.at("postprocess_end_steady_ns"));
  assert(d.at("postprocess_end_steady_ns") <= d.at("detector_result_ready_steady_ns"));

  assert(!detector.push_frame({}, timestamp, 999, nullptr));
  assert(!detector.push_frame(cv::Mat(10, 10, CV_8UC1), timestamp, 998, nullptr));
  assert(detector.push_frame(cv::Mat(720, 1280, CV_8UC3, cv::Scalar(80, 80, 80)),
                            std::chrono::steady_clock::now(), 125, metadata));
  const bool completed_before_shutdown = detector.read_frame(frame, 0ms);
  assert(detector.push_frame(cv::Mat(720, 1280, CV_8UC3, cv::Scalar(90, 90, 90)),
                            std::chrono::steady_clock::now(), 126, metadata));
  detector.shutdown();
  detector.shutdown();

  const auto counters = detector.diagnostics();
  assert(counters.at("push_attempts") == 6 && counters.at("accepted") == 4);
  assert(counters.at("processed_frames") == (completed_before_shutdown ? 2 : 1));
  assert(counters.at("pending_replaced_frames") == 1 && counters.at("queue_dropped_frames") == 1);
  assert(counters.at("empty_input_rejected") == 1);
  assert(counters.at("invalid_type_rejected") == 1 && counters.at("input_clone_failures") == 0);
  assert(counters.at("stop_pending_unprocessed_frames") == 1);
  assert(counters.at("stop_active_unprocessed_frames") == (completed_before_shutdown ? 0 : 1));
  assert(counters.at("stop_completed_unprocessed_frames") == (completed_before_shutdown ? 0 : 1));
  assert(counters.at("shutdown_complete") && counters.at("pending_depth") == 0);
  assert(counters.at("push_unaccounted_frames") == 0);
  assert(counters.at("slot_unaccounted_frames") == 0);
  assert(counters.at("inference_unaccounted_frames") == 0);
  assert(counters.at("completion_unaccounted_frames") == 0);

  // Real OpenVINO smoke checks the same one/two-slot implementation. The
  // deterministic 500-replacement and stop races above use Fake requests;
  // a fast real request cannot promise an externally observable in-flight
  // window while read_frame owns the consumer mutex.
  for (unsigned request_count : {1u, 2u}) {
    auto_aim::multithread::MultiThreadDetector real(config, false, request_count);
    real.set_diagnostics(true);
    const auto first_timestamp = std::chrono::steady_clock::now();
    assert(real.push_frame(cv::Mat(720, 1280, CV_8UC3, cv::Scalar(33, 33, 33)),
                           first_timestamp, 1000, metadata));
    auto_aim::multithread::MultiThreadDetector::DebugFrame result;
    std::optional<std::chrono::steady_clock::time_point> last_delivery;
    int delivered = 0;
    auto record_result = [&](bool ready) {
      if (!ready) return;
      if (last_delivery) assert(result.timestamp > *last_delivery);
      last_delivery = result.timestamp;
      ++delivered;
    };
    record_result(real.read_frame(result, 0ms));
    const auto second_timestamp = std::max(std::chrono::steady_clock::now(),
                                            first_timestamp + 1ns);
    assert(real.push_frame(cv::Mat(720, 1280, CV_8UC3, cv::Scalar(44, 44, 44)),
                           second_timestamp, 1001, metadata));
    record_result(real.read_frame(result, 0ms));
    const auto ready_deadline = std::chrono::steady_clock::now() + 30s;
    while (std::chrono::steady_clock::now() < ready_deadline) {
      const auto snapshot = real.diagnostics();
      if (snapshot.at("inference_started_frames") == 2 &&
          snapshot.at("inference_inflight_count") == 0 &&
          snapshot.at("completed_ready_count") == 0 &&
          snapshot.at("pending_depth") == 0) break;
      record_result(real.read_frame(result, 100ms));
    }
    real.shutdown();
    const auto counts = real.diagnostics();
    assert(counts.at("infer_request_count") == request_count);
    assert(counts.at("inference_started_frames") == 2);
    assert(counts.at("inference_completed_frames") == 2);
    assert(counts.at("processed_frames").get<int>() +
           counts.at("late_result_dropped_frames").get<int>() == 2);
    assert(delivered == counts.at("processed_frames").get<int>());
    assert(counts.at("push_unaccounted_frames") == 0);
    assert(counts.at("slot_unaccounted_frames") == 0);
    assert(counts.at("inference_unaccounted_frames") == 0);
    assert(counts.at("completion_unaccounted_frames") == 0);
    assert(counts.at("shutdown_complete").get<bool>());
  }
  // shutdown() must wake a consumer waiting for the first pending frame.
  {
    auto_aim::multithread::MultiThreadDetector idle_detector(config, false);
    std::atomic<bool> reader_started{false};
    bool idle_read_ok = true;
    std::thread idle_reader([&] {
      auto_aim::multithread::MultiThreadDetector::DebugFrame idle_frame;
      reader_started = true;
      idle_read_ok = idle_detector.read_frame(idle_frame, 30s);
    });
    const auto idle_deadline = std::chrono::steady_clock::now() + 2s;
    while (!reader_started && std::chrono::steady_clock::now() < idle_deadline)
      std::this_thread::yield();
    assert(reader_started);
    idle_detector.shutdown();
    idle_reader.join();
    assert(!idle_read_ok);
    auto_aim::multithread::MultiThreadDetector::DebugFrame after_shutdown;
    assert(!idle_detector.read_frame(after_shutdown, 0ms));
    const auto idle_counts = idle_detector.diagnostics();
    assert(idle_counts.at("shutdown_complete") && idle_counts.at("pending_depth") == 0);
  }
  std::cout << "Recognition async latest-pending ownership, timing and shutdown accounting PASS\n";
}

