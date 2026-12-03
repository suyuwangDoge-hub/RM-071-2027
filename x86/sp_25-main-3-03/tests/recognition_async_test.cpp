#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <chrono>
#include <iostream>

#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

int main(int argc, char ** argv)
{
  int full = 0;
  tools::ThreadSafeQueue<int> queue(1, [&] { ++full; });
  assert(queue.try_push(7));
  assert(!queue.try_push(8));
  assert(full == 1 && queue.pop() == 7);
  tools::ThreadSafeQueue<int, true> latest(1);
  assert(latest.try_push(3) && latest.try_push(4));
  assert(latest.pop() == 4);

  const std::string config = argc > 1 ? argv[1] : "configs/standard4.yaml";
  auto_aim::multithread::MultiThreadDetector detector(config, false);
  detector.set_diagnostics(true);
  auto_aim::multithread::MultiThreadDetector::DebugFrame frame;
  const auto empty_begin = std::chrono::steady_clock::now();
  assert(!detector.read_frame(frame, 20ms));
  assert(std::chrono::steady_clock::now() - empty_begin < 1s);

  cv::Mat source(720, 1280, CV_8UC3, cv::Scalar(40, 40, 40));
  const auto timestamp = std::chrono::steady_clock::now();
  const nlohmann::json metadata = {
    {"camera_frame_number", 47}, {"device_timestamp_raw", 918273645ULL},
    {"host_receive_steady_ns", 123456789}, {"test_tag", "same-frame"}};
  assert(detector.push_frame(source, timestamp, 123, metadata));
  source.setTo(cv::Scalar(200, 200, 200));
  std::vector<cv::Mat> memory_pressure;
  for (int i = 0; i < 8; ++i)
    memory_pressure.emplace_back(640, 640, CV_8UC3, cv::Scalar(i, i, i));

  const auto deadline = std::chrono::steady_clock::now() + 30s;
  bool ready = false;
  while (!ready && std::chrono::steady_clock::now() < deadline)
    ready = detector.read_frame(frame, 100ms);
  assert(ready);
  assert(frame.frame_id == 123 && frame.timestamp == timestamp);
  assert(frame.camera_metadata == metadata);
  assert(frame.image.size() == source.size() && frame.image.data != source.data);
  assert(cv::norm(frame.image, cv::Mat(frame.image.size(), CV_8UC3, cv::Scalar(40,40,40)),
                  cv::NORM_INF) == 0);

  const auto & d = frame.detector_diagnostics;
  assert(d.is_object() && d.at("frame_id") == 123);
  assert(d.at("timing_ms").at("inference").is_null());
  assert(d.at("timing_ms").at("async_submission_to_wait_completion").get<double>() >= 0);
  assert(d.at("timing_ms").at("queue_residence").get<double>() >= 0);
  assert(d.at("network_output_shape").is_array());
  assert(d.at("detection_start_steady_ns") <= d.at("async_submit_steady_ns"));
  assert(d.at("async_submit_steady_ns") <= d.at("async_start_return_steady_ns"));
  assert(d.at("async_start_return_steady_ns") <= d.at("queue_dequeue_steady_ns"));
  assert(d.at("queue_dequeue_steady_ns") <= d.at("wait_complete_steady_ns"));
  assert(d.at("wait_complete_steady_ns") <= d.at("detection_end_steady_ns"));

  assert(!detector.push_frame({}, timestamp, 999, nullptr));
  const auto counters = detector.diagnostics();
  assert(counters.at("push_attempts") == 2 && counters.at("accepted") == 1);
  assert(counters.at("processed_frames") == 1 && counters.at("queue_dropped_frames") == 0);
  assert(counters.at("empty_input_rejected") == 1);
  assert(!detector.read_frame(frame, 5ms));
  std::cout << "Recognition async input ownership, metadata, timeout and timing PASS\n";
}

