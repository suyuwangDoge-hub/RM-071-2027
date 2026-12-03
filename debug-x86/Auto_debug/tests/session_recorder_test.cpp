#include "tools/session_recorder.hpp"

#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
using json = nlohmann::json;
namespace fs = std::filesystem;

void check(bool condition, const std::string & message)
{
  if (!condition) throw std::runtime_error(message);
}

int64_t ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

tools::FrameMeta meta(int id, const cv::Mat & image)
{
  tools::FrameMeta value;
  value.frame_id = static_cast<std::uint64_t>(id);
  value.capture_timestamp_ns = ns();
  value.process_timestamp_ns = value.capture_timestamp_ns + 1000000;
  value.width = image.cols;
  value.height = image.rows;
  value.detect_ok = id % 2 == 0;
  value.armor_count = id % 2 == 0 ? 1 : 0;
  value.target_valid = id % 2 == 0;
  value.process_ms = 1.5;
  value.source_kind = "camera";
  return value;
}

json telemetry(int id, const cv::Mat & image)
{
  return {{"schema_version", 1},
          {"type", "vision_frame"},
          {"frame_id", id},
          {"timestamps",
           {{"capture_timestamp_ns", 1000 + id},
            {"process_timestamp_ns", 2000 + id},
            {"capture_time_source", "synthetic_test"}}},
          {"image", {{"width", image.cols}, {"height", image.rows}, {"is_raw", true}}},
          {"detections", json::array()},
          {"timings_ms", {{"loop", 1.5}}}};
}

std::size_t line_count(const fs::path & path)
{
  std::ifstream input(path);
  std::size_t count = 0;
  std::string line;
  while (std::getline(input, line)) ++count;
  return count;
}
}  // namespace

int main()
{
  const auto root =
    fs::temp_directory_path() /
    ("session_recorder_test_" +
     std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  fs::create_directories(root);

  try {
    YAML::Node config = YAML::Load(
      "session_recording:\n"
      "  enabled: true\n"
      "  record_raw_video: true\n"
      "  record_telemetry: true\n"
      "  record_events: true\n"
      "  max_video_queue: 64\n"
      "  max_telemetry_queue: 64\n"
      "  video_fps: 30\n"
      "  min_free_mb: 0\n");
    auto options = tools::SessionRecorder::options_from_yaml(config);
    options.output_dir = (root / "records").string();

    tools::SessionRecorder recorder("synthetic_config.yaml", config, options);
    check(recorder.recording_enabled(), "recorder did not initialize");
    check(!recorder.session_id().empty(), "session id is empty");
    check(!recorder.directory().empty(), "session directory is empty");
    check(fs::exists(recorder.config_snapshot_path()), "config snapshot missing");

    cv::Mat image(48, 64, CV_8UC3, cv::Scalar(40, 40, 40));
    for (int i = 0; i < 10; ++i) {
      image.setTo(cv::Scalar(40 + i, 40 + i, 40 + i));
      check(recorder.record_frame(image.clone(), meta(i, image), telemetry(i, image)),
            "normal frame rejected");
    }
    const auto status = recorder.finish("normal");
    check(status["recording"]["complete"].get<bool>(), "normal session incomplete");
    check(status["recording"]["counters"]["video_written"] == 10, "video count mismatch");
    check(status["recording"]["counters"]["frames_csv_written"] == 10, "csv count mismatch");
    check(status["recording"]["counters"]["vision_written"] == 10, "jsonl count mismatch");

    const fs::path directory = recorder.directory();
    for (const auto * name : {"frames.csv", "vision.jsonl", "events.jsonl",
                              "config_snapshot.yaml", "session_info.json", "raw_camera.avi"})
      check(fs::exists(directory / name), std::string("missing ") + name);
    check(line_count(directory / "frames.csv") == 11, "frames.csv line count");
    check(line_count(directory / "vision.jsonl") == 10, "vision.jsonl line count");

    std::ifstream info_stream(directory / "session_info.json");
    json info;
    info_stream >> info;
    check(info["schema_version"] == 1, "session_info schema");
    check(info["recording"]["complete"].get<bool>(), "session_info complete");

    cv::VideoCapture video((directory / "raw_camera.avi").string());
    check(video.isOpened(), "recorded video cannot be opened");
    int decoded = 0;
    cv::Mat decoded_frame;
    while (video.read(decoded_frame)) {
      check(decoded_frame.size() == image.size(), "decoded frame size changed");
      ++decoded;
    }
    check(decoded == 10, "decoded video frame count");
    check(recorder.finish("exception") == status, "finish is not idempotent");

    // Queue overflow must be accounted for, never silently discarded.
    YAML::Node overflow_config = YAML::Load("session_recording:\n  enabled: true\n");
    auto overflow_options = tools::SessionRecorder::options_from_yaml(overflow_config);
    overflow_options.output_dir = (root / "overflow").string();
    overflow_options.max_video_queue = 1;
    overflow_options.max_telemetry_queue = 2;
    overflow_options.video_fps = 30;
    overflow_options.min_free_mb = 0;
    tools::SessionRecorder overflow("synthetic_config.yaml", overflow_config, overflow_options);
    cv::Mat large(720, 1280, CV_8UC3, cv::Scalar(30, 30, 30));
    for (int i = 0; i < 40; ++i)
      overflow.record_frame(large.clone(), meta(i, large), telemetry(i, large));
    const auto overflow_status = overflow.finish("normal");
    const auto counters = overflow_status["recording"]["counters"];
    check(counters["frames_submitted"] == 40, "overflow submitted count");
    check(counters["video_written"].get<int>() + counters["video_dropped"].get<int>() == 40,
          "overflow video accounting");
    check(counters["frames_csv_written"].get<int>() + counters["telemetry_dropped"].get<int>() == 40,
          "overflow telemetry accounting");
    check(counters["video_dropped"].get<int>() > 0, "overflow did not exercise the video queue");
    check(!overflow_status["recording"]["complete"].get<bool>(), "overflow marked complete");

    // Low disk must stop video writing without crashing the process.
    YAML::Node disk_config = YAML::Load("session_recording:\n  enabled: true\n");
    auto disk_options = tools::SessionRecorder::options_from_yaml(disk_config);
    disk_options.output_dir = (root / "disk").string();
    disk_options.min_free_mb = 1e9;
    disk_options.max_video_queue = 2;
    disk_options.max_telemetry_queue = 4;
    tools::SessionRecorder disk("synthetic_config.yaml", disk_config, disk_options);
    check(disk.record_frame(image.clone(), meta(0, image), telemetry(0, image)), "disk frame");
    const auto disk_status = disk.finish("normal");
    check(disk_status["recording"]["counters"]["video_errors"].get<int>() > 0,
          "disk failure not reported");
    check(disk_status["recording"]["counters"]["frames_csv_written"].get<int>() == 1,
          "telemetry should survive video failure");
    check(!disk_status["recording"]["complete"].get<bool>(), "disk failure marked complete");

    // Destructor without finish must still close files and publish abnormal status.
    {
      YAML::Node unwind_config = YAML::Load("session_recording:\n  enabled: true\n");
      auto unwind_options = tools::SessionRecorder::options_from_yaml(unwind_config);
      unwind_options.output_dir = (root / "unwind").string();
      unwind_options.max_video_queue = 8;
      unwind_options.max_telemetry_queue = 8;
      tools::SessionRecorder unwind("synthetic_config.yaml", unwind_config, unwind_options);
      check(unwind.recording_enabled(), "unwind recorder did not initialize");
      check(unwind.record_frame(image.clone(), meta(0, image), telemetry(0, image)),
            "unwind frame rejected");
      check(unwind.record_frame(image.clone(), meta(1, image), telemetry(1, image)),
            "unwind frame rejected");
    }
    bool found_unwind = false;
    for (const auto & entry : fs::directory_iterator(root / "unwind")) {
      const auto info_path = entry.path() / "session_info.json";
      if (!fs::exists(info_path)) continue;
      std::ifstream stream(info_path);
      json info;
      stream >> info;
      check(info["finish_state"] == "abnormal_unwind", "unwind did not publish finish state");
      check(!info["recording"]["complete"].get<bool>(), "unwind marked complete");
      found_unwind = true;
    }
    check(found_unwind, "unwind session_info missing");

    // Initialization failure disables recording instead of terminating the caller.
    {
      std::ofstream blocker(root / "not_a_directory");
      blocker << "x";
      blocker.close();
      YAML::Node bad_config = YAML::Load("session_recording:\n  enabled: true\n");
      auto bad_options = tools::SessionRecorder::options_from_yaml(bad_config);
      bad_options.output_dir = (root / "not_a_directory").string();
      tools::SessionRecorder bad("synthetic_config.yaml", bad_config, bad_options);
      check(!bad.recording_enabled(), "invalid output_dir should disable recording");
      const auto bad_status = bad.finish("normal");
      check(bad_status.contains("initialization_error"), "initialization error not reported");
    }

    check(root.parent_path() == fs::temp_directory_path(), "unsafe fixture path");
    fs::remove_all(root);
    std::cout << "PASS session recorder files/video/telemetry/events/queues/disk failure\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << '\n';
    fs::remove_all(root);
    return 1;
  }
}
