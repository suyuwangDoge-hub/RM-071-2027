#include "session_recorder.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

#include <opencv2/videoio.hpp>

#include "tools/logger.hpp"

namespace tools
{
namespace
{
using json = nlohmann::json;
namespace fs = std::filesystem;
using namespace std::chrono_literals;

constexpr int SCHEMA_VERSION = 1;
constexpr const char * FRAMES_HEADER =
  "schema_version,frame_id,capture_timestamp_ns,process_timestamp_ns,video_file,"
  "video_frame_index,record_status,width,height,detect_ok,armor_count,target_valid,"
  "process_ms,source_kind,source_video_frame,source_video_time_s\n";

std::int64_t steady_ns(std::chrono::steady_clock::time_point t = std::chrono::steady_clock::now())
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

std::int64_t wall_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::system_clock::now().time_since_epoch())
    .count();
}

std::string local_time(const char * format)
{
  const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm calendar{};
  localtime_r(&now, &calendar);
  char buffer[64]{};
  std::strftime(buffer, sizeof(buffer), format, &calendar);
  return buffer;
}

void sanitize_numbers(json & value)
{
  if (value.is_number_float()) {
    if (!std::isfinite(value.get<double>())) value = nullptr;
    return;
  }
  if (value.is_object()) {
    for (auto & item : value.items()) sanitize_numbers(item.value());
    return;
  }
  if (value.is_array()) {
    for (auto & item : value) sanitize_numbers(item);
  }
}

std::string csv_cell(const std::string & value)
{
  if (value.find_first_of(",\"\n\r") == std::string::npos) return value;
  std::string quoted = "\"";
  for (char character : value) {
    if (character == '"') quoted += "\"\"";
    else quoted += character;
  }
  return quoted + '"';
}

int fourcc_from_string(const std::string & text)
{
  if (text.size() != 4) throw std::invalid_argument("video codec must be exactly four characters");
  return cv::VideoWriter::fourcc(text[0], text[1], text[2], text[3]);
}

std::string fourcc_to_string(int code)
{
  std::array<char, 5> text{};
  text[0] = static_cast<char>(code & 0xff);
  text[1] = static_cast<char>((code >> 8) & 0xff);
  text[2] = static_cast<char>((code >> 16) & 0xff);
  text[3] = static_cast<char>((code >> 24) & 0xff);
  return text.data();
}

json options_json(const SessionRecorder::Options & options)
{
  return {{"enabled", options.enabled},
          {"output_dir", options.output_dir},
          {"record_raw_video", options.record_raw_video},
          {"record_telemetry", options.record_telemetry},
          {"record_events", options.record_events},
          {"max_video_queue", options.max_video_queue},
          {"max_telemetry_queue", options.max_telemetry_queue},
          {"video_fps", options.video_fps},
          {"max_segment_frames", options.max_segment_frames},
          {"min_free_mb", options.min_free_mb},
          {"flush_interval_s", options.flush_interval_s},
          {"video_codec", options.video_codec},
          {"video_extension", options.video_extension}};
}
}  // namespace

struct SessionRecorder::Impl
{
  struct Frame
  {
    cv::Mat image;
    FrameMeta meta;
    json telemetry;
    std::atomic<int> video_state{0};  // 0 pending, 1 written, 2 not recorded, 3 error
    std::string video_file;
    std::int64_t video_index = -1;
    std::int64_t enqueued_ns = 0;
    std::mutex mutex;
    std::condition_variable changed;

    void set_video(int state, std::string file = {}, std::int64_t index = -1)
    {
      {
        std::lock_guard<std::mutex> lock(mutex);
        video_state.store(state);
        video_file = std::move(file);
        video_index = index;
      }
      changed.notify_all();
    }

    int wait_video()
    {
      std::unique_lock<std::mutex> lock(mutex);
      changed.wait(lock, [&] { return video_state.load() != 0; });
      return video_state.load();
    }
  };

  const std::string config_original;
  Options options;
  std::string session_id_value, directory_value, snapshot_path_value, init_error;
  bool enabled = false, finished = false;

  bool recording_enabled() const { return enabled; }
  bool video_enabled() const { return enabled && options.record_raw_video; }
  bool telemetry_enabled() const { return enabled && options.record_telemetry; }
  std::int64_t started_wall = 0, started_steady = 0;
  json final_status;

  std::ofstream frames_csv, vision_jsonl, events_jsonl;
  std::atomic<bool> video_failed{false}, telemetry_failed{false}, events_failed{false};

  std::atomic<std::uint64_t> frames_submitted{0}, frames_csv_written{0}, vision_written{0},
    frames_with_video{0}, video_written{0}, video_dropped{0}, telemetry_dropped{0},
    video_errors{0}, video_error_frames{0}, telemetry_errors{0}, events_written{0},
    events_dropped{0};
  std::atomic<std::size_t> video_peak{0}, telemetry_peak{0};

  std::mutex video_mutex, telemetry_mutex, events_mutex, finish_mutex;
  std::condition_variable video_ready, telemetry_ready;
  std::deque<std::shared_ptr<Frame>> video_queue, telemetry_queue;
  bool closing_video = false, closing_telemetry = false;
  std::deque<json> pending_events;

  std::thread video_thread, telemetry_thread;

  cv::VideoWriter writer;
  cv::Size video_size;
  std::string current_video_file, codec_used;
  std::int64_t video_index = 0, segment_position = 0;
  int file_number = 0;
  bool writer_open = false;
  std::chrono::steady_clock::time_point last_disk_check{};

  std::uint64_t last_reported_video_drop = 0, last_reported_telemetry_drop = 0;

  Impl(std::string config_path, const YAML::Node & config, Options requested)
  : config_original(std::move(config_path)), options(std::move(requested))
  {
    started_wall = wall_ns();
    started_steady = steady_ns();
    snapshot_path_value = config_original;
    if (!options.enabled) return;

    try {
      validate_options();
      const fs::path root(options.output_dir);
      std::error_code error;
      fs::create_directories(root, error);
      if (error) throw std::runtime_error("Cannot create recording root: " + error.message());

      const auto date = local_time("%Y-%m-%d");
      for (int number = 1; number <= 999; ++number) {
        const auto candidate = fmt::format("{}_{:03d}", date, number);
        error.clear();
        if (fs::create_directory(root / candidate, error)) {
          session_id_value = candidate;
          break;
        }
        if (error && error != std::errc::file_exists)
          throw std::runtime_error("Cannot create session directory: " + error.message());
      }
      if (session_id_value.empty()) throw std::runtime_error("All 999 session slots are occupied");
      directory_value = (root / session_id_value).string();

      snapshot_path_value = (fs::path(directory_value) / "config_snapshot.yaml").string();
      {
        std::ofstream snapshot(snapshot_path_value, std::ios::out | std::ios::trunc);
        snapshot << YAML::Dump(config);
        if (!snapshot) throw std::runtime_error("Cannot write config_snapshot.yaml");
      }

      frames_csv.open(fs::path(directory_value) / "frames.csv", std::ios::out | std::ios::trunc);
      if (!frames_csv) throw std::runtime_error("Cannot open frames.csv");
      frames_csv << FRAMES_HEADER;
      frames_csv.flush();
      if (!frames_csv) throw std::runtime_error("Cannot write frames.csv header");
      if (options.record_telemetry) {
        vision_jsonl.open(
          fs::path(directory_value) / "vision.jsonl", std::ios::out | std::ios::trunc);
        if (!vision_jsonl) throw std::runtime_error("Cannot open vision.jsonl");
      }
      if (options.record_events) {
        events_jsonl.open(
          fs::path(directory_value) / "events.jsonl", std::ios::out | std::ios::trunc);
        if (!events_jsonl) throw std::runtime_error("Cannot open events.jsonl");
      }

      enabled = true;
      write_initial_session_info();
      event("session_start",
            {{"config_source", config_original},
             {"config_snapshot", snapshot_path_value},
             {"session_directory", fs::absolute(directory_value).string()}},
            "info", -1);

      telemetry_thread = std::thread([this] { telemetry_loop(); });
      if (options.record_raw_video) video_thread = std::thread([this] { video_loop(); });
    } catch (const std::exception & error) {
      init_error = error.what();
      enabled = false;
      tools::logger()->error("[SessionRecorder] initialization failed: {}", init_error);
      close_files();
      write_error_session_info();
      stop_threads();
    }
  }

  ~Impl()
  {
    stop_threads();
    close_files();
  }

  void validate_options()
  {
    if (options.output_dir.empty()) throw std::invalid_argument("output_dir must not be empty");
    if (!std::isfinite(options.video_fps) || options.video_fps <= 0)
      throw std::invalid_argument("video_fps must be finite and positive");
    if (options.max_video_queue < 1 || options.max_telemetry_queue < 1)
      throw std::invalid_argument("recording queue capacities must be at least 1");
    if (options.max_segment_frames < 0)
      throw std::invalid_argument("max_segment_frames must be non-negative");
    if (!std::isfinite(options.min_free_mb) || options.min_free_mb < 0)
      throw std::invalid_argument("min_free_mb must be finite and non-negative");
    if (!std::isfinite(options.flush_interval_s) || options.flush_interval_s <= 0)
      throw std::invalid_argument("flush_interval_s must be finite and positive");
    if (options.video_codec.size() != 4)
      throw std::invalid_argument("video_codec must be exactly four characters");
    if (options.video_extension.empty())
      throw std::invalid_argument("video_extension must not be empty");
    if (options.video_extension.front() != '.') options.video_extension.insert(0, ".");
  }

  json counters_json() const
  {
    const auto video = video_written.load();
    const auto with_video = frames_with_video.load();
    return {{"frames_submitted", frames_submitted.load()},
            {"frames_csv_written", frames_csv_written.load()},
            {"vision_written", vision_written.load()},
            {"frames_with_video", with_video},
            {"video_written", video},
            {"video_dropped", video_dropped.load()},
            {"telemetry_dropped", telemetry_dropped.load()},
            {"video_errors", video_errors.load()},
            {"video_error_frames", video_error_frames.load()},
            {"telemetry_errors", telemetry_errors.load()},
            {"video_orphan_frames", video >= with_video ? video - with_video : 0},
            {"events_written", events_written.load()},
            {"events_dropped", events_dropped.load()},
            {"video_queue_peak", video_peak.load()},
            {"telemetry_queue_peak", telemetry_peak.load()},
            {"video_queue_capacity", options.max_video_queue},
            {"telemetry_queue_capacity", options.max_telemetry_queue},
            {"video_codec", codec_used.empty() ? json(nullptr) : json(codec_used)}};
  }

  json initial_info(const std::string & status) const
  {
    return {{"schema_version", SCHEMA_VERSION},
            {"type", "session_info"},
            {"session_id", session_id_value},
            {"status", status},
            {"directory", directory_value.empty() ? json(nullptr) : json(fs::absolute(directory_value).string())},
            {"started_wall_unix_ns", started_wall},
            {"started_steady_ns", started_steady},
            {"clock",
             {{"source", "std::chrono::steady_clock"},
              {"unit", "ns"},
              {"epoch", "monotonic"},
              {"wall_anchor_unix_ns", started_wall},
              {"wall_anchor_steady_ns", started_steady}}},
            {"recording", {{"options", options_json(options)}}},
            {"files",
             {{"video", options.record_raw_video ? json("raw_camera.avi") : json(nullptr)},
              {"frames_csv", "frames.csv"},
              {"vision_jsonl", options.record_telemetry ? json("vision.jsonl") : json(nullptr)},
              {"events_jsonl", options.record_events ? json("events.jsonl") : json(nullptr)},
              {"config_snapshot", "config_snapshot.yaml"},
              {"session_info", "session_info.json"}}},
            {"schema_note",
             "schema_version applies to frames.csv rows, vision.jsonl and events.jsonl"}};
  }

  void write_json_file(const fs::path & path, const json & value)
  {
    std::ofstream output(path.string() + ".tmp", std::ios::out | std::ios::trunc);
    output << value.dump(2) << '\n';
    output.close();
    if (!output) throw std::runtime_error("Cannot write " + path.string());
    std::error_code error;
    fs::rename(path.string() + ".tmp", path, error);
    if (error) throw std::runtime_error("Cannot rename " + path.string() + ": " + error.message());
  }

  void write_initial_session_info()
  {
    write_json_file(fs::path(directory_value) / "session_info.json", initial_info("recording"));
  }

  void write_error_session_info()
  {
    if (directory_value.empty()) return;
    try {
      auto info = initial_info("initialization_failed");
      info["error"] = init_error;
      write_json_file(fs::path(directory_value) / "session_info.json", info);
    } catch (const std::exception & error) {
      tools::logger()->error("[SessionRecorder] cannot write error session_info: {}", error.what());
    }
  }

  void close_files()
  {
    if (frames_csv.is_open()) frames_csv.close();
    if (vision_jsonl.is_open()) vision_jsonl.close();
    if (events_jsonl.is_open()) events_jsonl.close();
  }

  void stop_threads()
  {
    {
      std::lock_guard<std::mutex> lock(video_mutex);
      closing_video = true;
    }
    video_ready.notify_all();
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex);
      closing_telemetry = true;
    }
    telemetry_ready.notify_all();
    if (video_thread.joinable()) video_thread.join();
    if (telemetry_thread.joinable()) telemetry_thread.join();
  }

  bool record_frame(cv::Mat image, const FrameMeta & meta, json telemetry)
  {
    if (!enabled) return false;
    ++frames_submitted;
    auto frame = std::make_shared<Frame>();
    frame->meta = meta;
    frame->telemetry = std::move(telemetry);
    frame->enqueued_ns = steady_ns();

    bool telemetry_queued = false;
    {
      std::lock_guard<std::mutex> lock(telemetry_mutex);
      if (closing_telemetry || telemetry_queue.size() >= options.max_telemetry_queue) {
        ++telemetry_dropped;
      } else {
        telemetry_queue.push_back(frame);
        telemetry_peak.store(std::max(telemetry_peak.load(), telemetry_queue.size()));
        telemetry_queued = true;
      }
    }
    if (telemetry_queued) telemetry_ready.notify_one();

    // Telemetry/CSV is submitted first.  If it is dropped, the video frame is
    // dropped too so every written video frame always has a CSV/JSONL index.
    bool video_queued = false;
    if (options.record_raw_video && telemetry_queued && !image.empty()) {
      std::lock_guard<std::mutex> lock(video_mutex);
      if (!closing_video && video_queue.size() < options.max_video_queue) {
        frame->image = std::move(image);
        video_queue.push_back(frame);
        video_peak.store(std::max(video_peak.load(), video_queue.size()));
        video_queued = true;
      }
    }
    if (video_queued) {
      video_ready.notify_one();
    } else {
      frame->image.release();
      frame->set_video(2);
      if (options.record_raw_video) ++video_dropped;
    }
    return telemetry_queued;
  }

  void event(
    const std::string & name, json details = {}, const std::string & severity = "info",
    std::int64_t frame_id = -1)
  {
    if (!enabled || !options.record_events || events_failed.load()) return;
    json record = {{"schema_version", SCHEMA_VERSION},
                   {"type", "event"},
                   {"session_id", session_id_value},
                   {"event", name},
                   {"severity", severity},
                   {"timestamp_ns", steady_ns()},
                   {"wall_unix_ns", wall_ns()},
                   {"frame_id", frame_id < 0 ? json(nullptr) : json(frame_id)},
                   {"details", details.is_null() ? json::object() : std::move(details)}};
    {
      std::lock_guard<std::mutex> lock(events_mutex);
      if (pending_events.size() >= 1024) {
        ++events_dropped;
        return;
      }
      pending_events.push_back(std::move(record));
    }
    telemetry_ready.notify_one();
  }

  void write_event(const json & record)
  {
    if (!events_jsonl.is_open() || events_failed.load()) return;
    json safe = record;
    sanitize_numbers(safe);
    events_jsonl << safe.dump() << '\n';
    if (!events_jsonl) {
      events_failed.store(true);
      tools::logger()->error("[SessionRecorder] events.jsonl write failed");
      return;
    }
    ++events_written;
  }

  void drain_events()
  {
    if (!events_jsonl.is_open() || events_failed.load()) {
      std::lock_guard<std::mutex> lock(events_mutex);
      pending_events.clear();
      return;
    }
    std::deque<json> local;
    {
      std::lock_guard<std::mutex> lock(events_mutex);
      local.swap(pending_events);
    }
    for (const auto & record : local) write_event(record);
  }

  void report_drops()
  {
    if (!events_jsonl.is_open() || events_failed.load()) return;
    const auto video = video_dropped.load();
    if (video > last_reported_video_drop) {
      write_event({{"schema_version", SCHEMA_VERSION},
                   {"type", "event"},
                   {"session_id", session_id_value},
                   {"event", "video_queue_drop"},
                   {"severity", "warning"},
                   {"timestamp_ns", steady_ns()},
                   {"wall_unix_ns", wall_ns()},
                   {"frame_id", nullptr},
                   {"details", {{"dropped_total", video},
                                {"new_drops", video - last_reported_video_drop},
                                {"queue_capacity", options.max_video_queue}}}});
      last_reported_video_drop = video;
    }
    const auto telemetry = telemetry_dropped.load();
    if (telemetry > last_reported_telemetry_drop) {
      write_event({{"schema_version", SCHEMA_VERSION},
                   {"type", "event"},
                   {"session_id", session_id_value},
                   {"event", "telemetry_queue_drop"},
                   {"severity", "warning"},
                   {"timestamp_ns", steady_ns()},
                   {"wall_unix_ns", wall_ns()},
                   {"frame_id", nullptr},
                   {"details", {{"dropped_total", telemetry},
                                {"new_drops", telemetry - last_reported_telemetry_drop},
                                {"queue_capacity", options.max_telemetry_queue}}}});
      last_reported_telemetry_drop = telemetry;
    }
  }

  void video_loop()
  {
    tools::logger()->info("[SessionRecorder] video worker started");
    try {
      while (true) {
        std::shared_ptr<Frame> frame;
        {
          std::unique_lock<std::mutex> lock(video_mutex);
          video_ready.wait(lock, [&] { return closing_video || !video_queue.empty(); });
          if (video_queue.empty()) {
            if (closing_video) break;
            continue;
          }
          frame = std::move(video_queue.front());
          video_queue.pop_front();
        }
        if (video_failed.load()) {
          ++video_error_frames;
          frame->set_video(3);
          frame->image.release();
          continue;
        }
        try {
          write_video_frame(frame);
        } catch (const std::exception & error) {
          video_failed.store(true);
          ++video_errors;
          ++video_error_frames;
          frame->set_video(3);
          frame->image.release();
          tools::logger()->error("[SessionRecorder] video recording stopped: {}", error.what());
          event("video_error",
                {{"message", error.what()}, {"frame_id", frame->meta.frame_id}}, "error",
                static_cast<std::int64_t>(frame->meta.frame_id));
        }
      }
    } catch (const std::exception & error) {
      video_failed.store(true);
      ++video_errors;
      tools::logger()->error("[SessionRecorder] video worker failed: {}", error.what());
      event("video_worker_error", {{"message", error.what()}}, "error");
    }
    std::deque<std::shared_ptr<Frame>> remaining;
    {
      std::lock_guard<std::mutex> lock(video_mutex);
      remaining.swap(video_queue);
    }
    for (auto & frame : remaining) {
      ++video_error_frames;
      frame->set_video(3);
      frame->image.release();
    }
    close_writer();
    event("video_close",
          {{"written", video_written.load()}, {"errors", video_errors.load()}}, "info");
    tools::logger()->info("[SessionRecorder] video worker stopped");
  }

  void open_writer(cv::Size size)
  {
    close_writer();
    const auto filename = file_number == 0
                            ? std::string("raw_camera") + options.video_extension
                            : fmt::format("raw_camera_{:02d}{}", file_number, options.video_extension);
    ++file_number;
    std::vector<std::string> codecs;
    codecs.push_back(options.video_codec);
    for (const auto * fallback : {"MJPG", "XVID", "FFV1"})
      if (codecs.front() != fallback) codecs.push_back(fallback);

    const auto path = (fs::path(directory_value) / filename).string();
    for (const auto & codec : codecs) {
      writer.release();
      if (writer.open(path, fourcc_from_string(codec), options.video_fps, size)) {
        writer_open = true;
        video_size = size;
        current_video_file = filename;
        codec_used = codec;
        video_index = 0;
        segment_position = 0;
        event("video_open",
              {{"file", filename},
               {"codec", codec},
               {"fps", options.video_fps},
               {"width", size.width},
               {"height", size.height}},
              "info");
        return;
      }
    }
    writer.release();
    throw std::runtime_error("Cannot open an AVI encoder (tried " + options.video_codec +
                             ", MJPG, XVID, FFV1)");
  }

  void close_writer()
  {
    if (writer.isOpened()) writer.release();
    writer_open = false;
  }

  void check_disk()
  {
    if (options.min_free_mb <= 0) return;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_disk_check < 1s) return;
    last_disk_check = now;
    std::error_code error;
    const auto space = fs::space(directory_value, error);
    if (error) return;
    const auto minimum = static_cast<std::uintmax_t>(options.min_free_mb * 1024.0 * 1024.0);
    if (space.available < minimum)
      throw std::runtime_error("disk free space below configured min_free_mb");
  }

  void write_video_frame(const std::shared_ptr<Frame> & frame)
  {
    if (frame->image.empty()) throw std::runtime_error("empty image submitted to video worker");
    check_disk();
    if (!writer_open || video_size != frame->image.size() ||
        (options.max_segment_frames > 0 && segment_position >= options.max_segment_frames))
      open_writer(frame->image.size());
    if (!writer.isOpened()) throw std::runtime_error("video writer is not open");

    writer.write(frame->image);
    if (!writer.isOpened()) throw std::runtime_error("video writer failed during write");
    const auto file = current_video_file;
    const auto index = video_index++;
    ++segment_position;
    ++video_written;
    frame->set_video(1, file, index);
    frame->image.release();
  }

  static std::string record_status(int video_state, const Options & options)
  {
    if (video_state == 1) return "recorded";
    if (video_state == 3) return "video_error";
    return options.record_raw_video ? "video_dropped" : "video_disabled";
  }

  void write_frame(const std::shared_ptr<Frame> & frame, int video_state)
  {
    if (telemetry_failed.load()) return;
    const auto status = record_status(video_state, options);
    const bool has_video = video_state == 1;
    const auto & meta = frame->meta;

    std::ostringstream csv;
    csv << SCHEMA_VERSION << ',' << meta.frame_id << ',' << meta.capture_timestamp_ns << ','
        << meta.process_timestamp_ns << ',' << (has_video ? csv_cell(frame->video_file) : "")
        << ',' << (has_video ? std::to_string(frame->video_index) : "") << ',' << status << ','
        << meta.width << ',' << meta.height << ',' << (meta.detect_ok ? 1 : 0) << ','
        << meta.armor_count << ',' << (meta.target_valid ? 1 : 0) << ','
        << (std::isfinite(meta.process_ms) ? fmt::format("{:.3f}", meta.process_ms) : "")
        << ',' << csv_cell(meta.source_kind) << ','
        << (meta.source_video_frame >= 0 ? std::to_string(meta.source_video_frame) : "") << ','
        << (meta.source_video_time_s >= 0 ? fmt::format("{:.6f}", meta.source_video_time_s) : "")
        << '\n';
    frames_csv << csv.str();
    if (!frames_csv) throw std::runtime_error("frames.csv write failed");
    ++frames_csv_written;
    if (has_video) ++frames_with_video;

    if (options.record_telemetry) {
      json record = frame->telemetry.is_object() ? std::move(frame->telemetry) : json::object();
      // 2026-12-06：schema_version 保留（check_session 逐帧校验）；
      // type/session_id 只在 session_info.json 里写，不再每帧重复。
      record["schema_version"] = SCHEMA_VERSION;
      record["frame_id"] = meta.frame_id;
      if (!record.contains("timestamps") || !record["timestamps"].is_object())
        record["timestamps"] = {{"capture_timestamp_ns", meta.capture_timestamp_ns},
                                {"process_timestamp_ns", meta.process_timestamp_ns}};
      record["record"] = {
        {"record_status", status},
        {"video_file", has_video ? json(frame->video_file) : json(nullptr)},
        {"video_frame_index", has_video ? json(frame->video_index) : json(nullptr)}};
      if (record.contains("timings_ms") && record["timings_ms"].is_object())
        record["timings_ms"]["record_queue_age_ms"] =
          std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() -
            std::chrono::steady_clock::time_point(std::chrono::nanoseconds(frame->enqueued_ns)))
            .count();
      sanitize_numbers(record);
      vision_jsonl << record.dump() << '\n';
      if (!vision_jsonl) throw std::runtime_error("vision.jsonl write failed");
      ++vision_written;
    }
  }

  void flush_if_due(std::chrono::steady_clock::time_point & last_flush)
  {
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_flush).count() < options.flush_interval_s) return;
    frames_csv.flush();
    if (!frames_csv) throw std::runtime_error("frames.csv flush failed");
    if (vision_jsonl.is_open()) {
      vision_jsonl.flush();
      if (!vision_jsonl) throw std::runtime_error("vision.jsonl flush failed");
    }
    if (events_jsonl.is_open()) {
      events_jsonl.flush();
      if (!events_jsonl) events_failed.store(true);
    }
    last_flush = now;
  }

  void telemetry_loop()
  {
    tools::logger()->info("[SessionRecorder] telemetry worker started");
    auto last_flush = std::chrono::steady_clock::now();
    try {
      while (true) {
        std::shared_ptr<Frame> frame;
        {
          std::unique_lock<std::mutex> lock(telemetry_mutex);
          telemetry_ready.wait_for(lock, 500ms, [&] {
            return closing_telemetry || !telemetry_queue.empty();
          });
          if (telemetry_queue.empty()) {
            if (closing_telemetry) break;
          } else {
            frame = std::move(telemetry_queue.front());
            telemetry_queue.pop_front();
          }
        }
        if (frame) {
          const auto video_state = frame->wait_video();
          write_frame(frame, video_state);
        }
        report_drops();
        drain_events();
        flush_if_due(last_flush);
      }
    } catch (const std::exception & error) {
      telemetry_failed.store(true);
      ++telemetry_errors;
      tools::logger()->error("[SessionRecorder] telemetry recording stopped: {}", error.what());
      event("telemetry_error", {{"message", error.what()}}, "error");
    }

    while (true) {
      std::shared_ptr<Frame> frame;
      {
        std::lock_guard<std::mutex> lock(telemetry_mutex);
        if (telemetry_queue.empty()) break;
        frame = std::move(telemetry_queue.front());
        telemetry_queue.pop_front();
      }
      if (!frame) continue;
      const auto video_state = frame->wait_video();
      try {
        write_frame(frame, video_state);
      } catch (const std::exception &) {
        telemetry_failed.store(true);
        ++telemetry_errors;
      }
    }
    try {
      frames_csv.flush();
      if (vision_jsonl.is_open()) vision_jsonl.flush();
      if (events_jsonl.is_open()) events_jsonl.flush();
    } catch (const std::exception &) {
      telemetry_failed.store(true);
    }
    report_drops();
    drain_events();
    tools::logger()->info("[SessionRecorder] telemetry worker stopped");
  }

  json build_final(const std::string & state, json extra)
  {
    const auto counters = counters_json();
    json files = json::array();
    std::uintmax_t total_bytes = 0;
    std::error_code error;
    for (const auto & entry : fs::directory_iterator(directory_value, error)) {
      if (error) break;
      if (!entry.is_regular_file()) continue;
      const auto name = entry.path().filename().string();
      if (name.rfind("raw_camera", 0) != 0) continue;
      const auto size = entry.file_size(error);
      if (error) continue;
      files.push_back({{"file", name}, {"bytes", size}});
      total_bytes += size;
    }
    const auto complete = (state == "normal" || state == "interrupted") && init_error.empty() &&
                          !video_failed.load() && !telemetry_failed.load() &&
                          !events_failed.load() && video_dropped.load() == 0 &&
                          telemetry_dropped.load() == 0 && video_errors.load() == 0 &&
                          telemetry_errors.load() == 0 && events_dropped.load() == 0;

    json info = extra.is_object() ? std::move(extra) : json::object();
    info["schema_version"] = SCHEMA_VERSION;
    info["type"] = "session_info";
    info["session_id"] = session_id_value;
    info["status"] = init_error.empty() ? "finished" : "initialization_failed";
    info["finish_state"] = state;
    info["directory"] = fs::absolute(directory_value).string();
    info["started_wall_unix_ns"] = started_wall;
    info["started_steady_ns"] = started_steady;
    info["finished_wall_unix_ns"] = wall_ns();
    info["finished_steady_ns"] = steady_ns();
    info["duration_s"] =
      std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                   std::chrono::steady_clock::time_point(
                                     std::chrono::nanoseconds(started_steady)))
        .count();
    info["clock"] = {{"source", "std::chrono::steady_clock"},
                     {"unit", "ns"},
                     {"epoch", "monotonic"},
                     {"wall_anchor_unix_ns", started_wall},
                     {"wall_anchor_steady_ns", started_steady},
                     {"note",
                      "capture_timestamp_ns is host receipt time after the camera SDK returns; "
                      "exposure/device clock alignment is not available"}};
    info["recording"] = {{"options", options_json(options)},
                         {"counters", counters},
                         {"video_files", files},
                         {"video_bytes", total_bytes},
                         {"complete", complete}};
    info["files"] = {{"video", options.record_raw_video ? json("raw_camera.avi") : json(nullptr)},
                     {"frames_csv", "frames.csv"},
                     {"vision_jsonl", options.record_telemetry ? json("vision.jsonl") : json(nullptr)},
                     {"events_jsonl", options.record_events ? json("events.jsonl") : json(nullptr)},
                     {"config_snapshot", "config_snapshot.yaml"},
                     {"session_info", "session_info.json"}};
    if (!init_error.empty()) info["error"] = init_error;
    return info;
  }

  json finish(const std::string & state, json extra = {})
  {
    std::lock_guard<std::mutex> lock(finish_mutex);
    if (finished) return final_status;
    finished = true;
    if (!options.enabled) {
      final_status = {{"enabled", false}, {"state", state}};
      return final_status;
    }
    if (!enabled && !init_error.empty()) {
      final_status = {{"enabled", false},
                      {"initialization_error", init_error},
                      {"counters", counters_json()},
                      {"state", state}};
      return final_status;
    }

    {
      std::lock_guard<std::mutex> queue_lock(video_mutex);
      closing_video = true;
    }
    video_ready.notify_all();
    {
      std::lock_guard<std::mutex> queue_lock(telemetry_mutex);
      closing_telemetry = true;
    }
    telemetry_ready.notify_all();
    if (video_thread.joinable()) video_thread.join();
    if (telemetry_thread.joinable()) telemetry_thread.join();

    report_drops();
    drain_events();
    if (events_jsonl.is_open() && !events_failed.load()) {
      write_event({{"schema_version", SCHEMA_VERSION},
                   {"type", "event"},
                   {"session_id", session_id_value},
                   {"event", "session_finish"},
                   {"severity", "info"},
                   {"timestamp_ns", steady_ns()},
                   {"wall_unix_ns", wall_ns()},
                   {"frame_id", nullptr},
                   {"details", {{"state", state}, {"counters", counters_json()}}}});
      events_jsonl.flush();
    }
    try {
      frames_csv.flush();
      if (vision_jsonl.is_open()) vision_jsonl.flush();
    } catch (const std::exception & error) {
      telemetry_failed.store(true);
      ++telemetry_errors;
      tools::logger()->error("[SessionRecorder] final flush failed: {}", error.what());
    }
    close_files();

    final_status = build_final(state, std::move(extra));
    try {
      write_json_file(fs::path(directory_value) / "session_info.json", final_status);
    } catch (const std::exception & error) {
      final_status["status_write_error"] = error.what();
      tools::logger()->error("[SessionRecorder] session_info write failed: {}", error.what());
    }
    tools::logger()->info(
      "[SessionRecorder] session {} closed: video={}, video_dropped={}, telemetry_dropped={}",
      session_id_value, video_written.load(), video_dropped.load(), telemetry_dropped.load());
    return final_status;
  }
};

SessionRecorder::SessionRecorder(
  const std::string & config_path, const YAML::Node & config, const Options & options)
: impl_(std::make_unique<Impl>(config_path, config, options))
{
}

SessionRecorder::~SessionRecorder()
{
  if (!impl_) return;
  try {
    impl_->finish("abnormal_unwind");
  } catch (const std::exception & error) {
    tools::logger()->error("[SessionRecorder] destructor finish failed: {}", error.what());
  }
}

SessionRecorder::Options SessionRecorder::options_from_yaml(const YAML::Node & config)
{
  Options options;
  const auto recording = config["session_recording"];
  const auto legacy_mode = config["record_mode"].as<std::string>("");
  const auto legacy_root = config["record_root"].as<std::string>("records");

  if (recording && recording.IsMap()) {
    options.enabled = recording["enabled"].as<bool>(true);
    options.output_dir = recording["output_dir"].as<std::string>(legacy_root);
    options.record_raw_video = recording["record_raw_video"].as<bool>(true);
    options.record_telemetry = recording["record_telemetry"].as<bool>(true);
    options.record_events = recording["record_events"].as<bool>(true);
    options.max_video_queue = static_cast<std::size_t>(
      std::max(1, recording["max_video_queue"].as<int>(
                    config["record_queue_capacity"].as<int>(32))));
    options.max_telemetry_queue = static_cast<std::size_t>(
      std::max(1, recording["max_telemetry_queue"].as<int>(2048)));
    options.video_fps = recording["video_fps"].as<double>(config["record_fps"].as<double>(30));
    options.max_segment_frames =
      recording["max_segment_frames"].as<int>(config["record_segment_frames"].as<int>(0));
    options.min_free_mb =
      recording["min_free_mb"].as<double>(config["record_min_free_mb"].as<double>(256));
    options.flush_interval_s = recording["flush_interval_s"].as<double>(1.0);
    options.video_codec = recording["video_codec"].as<std::string>("MJPG");
    options.video_extension = recording["video_extension"].as<std::string>(".avi");
  } else {
    options.output_dir = legacy_root;
    options.enabled = legacy_mode.empty() ? true : legacy_mode != "off";
    options.record_raw_video = legacy_mode.empty() ? true : legacy_mode == "video";
    options.record_telemetry = legacy_mode.empty() ? true : legacy_mode != "off";
    options.record_events = true;
    options.max_video_queue =
      static_cast<std::size_t>(std::max(1, config["record_queue_capacity"].as<int>(32)));
    options.max_telemetry_queue = 2048;
    options.video_fps = config["record_fps"].as<double>(30);
    options.max_segment_frames = config["record_segment_frames"].as<int>(0);
    options.min_free_mb = config["record_min_free_mb"].as<double>(256);
    options.flush_interval_s = 1.0;
  }

  if (options.output_dir.empty()) options.output_dir = "records";
  if (!std::isfinite(options.video_fps) || options.video_fps <= 0)
    throw std::invalid_argument("video_fps must be finite and positive");
  if (options.max_video_queue < 1) options.max_video_queue = 1;
  if (options.max_telemetry_queue < 1) options.max_telemetry_queue = 1;
  if (options.max_segment_frames < 0) options.max_segment_frames = 0;
  if (!std::isfinite(options.min_free_mb) || options.min_free_mb < 0) options.min_free_mb = 0;
  if (!std::isfinite(options.flush_interval_s) || options.flush_interval_s <= 0)
    options.flush_interval_s = 1.0;
  if (options.video_codec.size() != 4) options.video_codec = "MJPG";
  if (options.video_extension.empty()) options.video_extension = ".avi";
  if (options.video_extension.front() != '.') options.video_extension.insert(0, ".");
  return options;
}

bool SessionRecorder::recording_enabled() const { return impl_->recording_enabled(); }
bool SessionRecorder::recording_active() const
{
  return impl_ && impl_->enabled && !impl_->finished && impl_->init_error.empty();
}
bool SessionRecorder::video_enabled() const { return impl_->video_enabled(); }
bool SessionRecorder::telemetry_enabled() const { return impl_->telemetry_enabled(); }
const std::string & SessionRecorder::session_id() const { return impl_->session_id_value; }
const std::string & SessionRecorder::directory() const { return impl_->directory_value; }
const std::string & SessionRecorder::config_snapshot_path() const
{
  return impl_->snapshot_path_value;
}
const std::string & SessionRecorder::initialization_error() const { return impl_->init_error; }

bool SessionRecorder::record_frame(cv::Mat image, const FrameMeta & meta, json telemetry)
{
  return impl_->record_frame(std::move(image), meta, std::move(telemetry));
}

void SessionRecorder::event(
  const std::string & name, json details, const std::string & severity, std::int64_t frame_id)
{
  impl_->event(name, std::move(details), severity, frame_id);
}

json SessionRecorder::finish(const std::string & state, json extra)
{
  return impl_->finish(state, std::move(extra));
}

void SessionRecorder::start(
  const std::string & config_path, const YAML::Node & config, const Options & options)
{
  if (!options.enabled) throw std::invalid_argument("SessionRecorder::start requires enabled options");
  impl_->finish("restart");
  impl_ = std::make_unique<Impl>(config_path, config, options);
}

json SessionRecorder::counters() const { return impl_->counters_json(); }

}  // namespace tools
