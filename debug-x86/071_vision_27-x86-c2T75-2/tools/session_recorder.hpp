#ifndef TOOLS__SESSION_RECORDER_HPP
#define TOOLS__SESSION_RECORDER_HPP

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

namespace tools
{
// Lightweight per-frame values needed by frames.csv.  They are built on the
// self-aim thread, but no formatting or disk I/O happens there.
struct FrameMeta
{
  std::uint64_t frame_id = 0;
  std::int64_t capture_timestamp_ns = 0;  // host steady clock, frame receipt
  std::int64_t process_timestamp_ns = 0;  // host steady clock, vision done
  int width = 0;
  int height = 0;
  bool detect_ok = false;
  int armor_count = 0;
  bool target_valid = false;
  double process_ms = 0;
  std::string source_kind = "camera";  // camera | video
  std::int64_t source_video_frame = -1;
  double source_video_time_s = -1;
};

// One run = one directory:
//   raw_camera.avi, frames.csv, vision.jsonl, events.jsonl,
//   config_snapshot.yaml, session_info.json
//
// record_frame() only moves the image into a bounded queue and locks the queue
// mutex briefly.  Video encoding, JSON formatting, CSV writing and flushing run
// on the recorder's worker threads.
class SessionRecorder
{
public:
  struct Options
  {
    bool enabled = true;
    std::string output_dir = "records";
    bool record_raw_video = true;
    bool record_telemetry = true;
    bool record_events = true;
    std::size_t max_video_queue = 32;
    std::size_t max_telemetry_queue = 2048;
    double video_fps = 30.0;
    int max_segment_frames = 0;  // <= 0: one file unless image size changes
    double min_free_mb = 256.0;
    double flush_interval_s = 1.0;
    std::string video_codec = "MJPG";
    std::string video_extension = ".avi";
  };

  SessionRecorder(
    const std::string & config_path, const YAML::Node & config, const Options & options);
  ~SessionRecorder();

  SessionRecorder(const SessionRecorder &) = delete;
  SessionRecorder & operator=(const SessionRecorder &) = delete;

  static Options options_from_yaml(const YAML::Node & config);

  bool recording_enabled() const;
  bool recording_active() const;
  bool video_enabled() const;
  bool telemetry_enabled() const;

  const std::string & session_id() const;
  const std::string & directory() const;
  const std::string & config_snapshot_path() const;
  const std::string & initialization_error() const;

  // Takes the image by value so the caller can std::move() its owned raw frame.
  // The image is never drawn on by this class.  Returns true if the frame was
  // accepted by at least one bounded queue.
  bool record_frame(cv::Mat image, const FrameMeta & meta, nlohmann::json telemetry = {});

  // Non-blocking: appends to an in-memory bounded event queue which the telemetry
  // worker writes to events.jsonl.  Never performs disk I/O on the caller thread.
  void event(
    const std::string & name, nlohmann::json details = {},
    const std::string & severity = "info", std::int64_t frame_id = -1);

  // Drains queues, closes all files and writes session_info.json.  Idempotent.
  nlohmann::json finish(const std::string & state, nlohmann::json extra = {});
  // Close the previous session (if any) and open a fresh one on the same
  // SessionRecorder. Used by "开始录制" in the live workbench without
  // restarting the vision process.
  void start(
    const std::string & config_path, const YAML::Node & config, const Options & options);
  nlohmann::json counters() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace tools

#endif  // TOOLS__SESSION_RECORDER_HPP
