#include <fmt/core.h>

#include <chrono>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/multithread/commandgener.hpp"
#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"
#include "tools/session_recorder.hpp"

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard4_T75.yaml | yaml config path }"
  "{recognition-only | false | disable board communication, keep detection and recording }"
  "{video | | offline recognition source video }"
  "{frames | 0 | maximum processed frames; 0 unlimited }"
  "{headless | false | disable display }"
  "{infer-requests | | override YAML infer_request_count (1 or 2) }"
  "{disable-dt-gap-reset | false | experimental: keep true tracker dt after 100ms }"
  "{record-mode | | off, log, or video; default from yaml }";

using namespace std::chrono;

namespace
{
using json = nlohmann::json;
namespace fs = std::filesystem;

// Live yaw/pitch compensation edit from the desktop monitor: loopback UDP JSON,
// for example {"yaw_offset_deg": -1.5, "pitch_offset_deg": 0.25}.
class LiveOffsetServer
{
public:
  LiveOffsetServer(auto_aim::Aimer & aimer, int port) : aimer_(aimer)
  {
    if (port <= 0 || port > 65535)
      throw std::invalid_argument("live_offset_port must be 1..65535");
    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_ < 0) throw std::runtime_error("Cannot create live-offset UDP socket");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
      const int error = errno;
      ::close(socket_);
      socket_ = -1;
      throw std::runtime_error(
        "Cannot bind live-offset UDP 127.0.0.1:" + std::to_string(port) + ": " +
        std::strerror(error));
    }
    timeval timeout{};
    timeout.tv_sec = 0;
    timeout.tv_usec = 200000;
    ::setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    thread_ = std::thread([this] { run(); });
    tools::logger()->info("[live_offsets] listening on 127.0.0.1:{} for real-time offset edits", port);
  }

  ~LiveOffsetServer()
  {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    if (socket_ >= 0) ::close(socket_);
  }

private:
  void run()
  {
    std::array<char, 512> buffer{};
    while (!stop_) {
      const auto received = ::recv(socket_, buffer.data(), buffer.size() - 1, 0);
      if (received <= 0) continue;
      try {
        const auto message = json::parse(std::string(buffer.data(), static_cast<std::size_t>(received)));
        const auto yaw = message.at("yaw_offset_deg").get<double>();
        const auto pitch = message.at("pitch_offset_deg").get<double>();
        if (!std::isfinite(yaw) || !std::isfinite(pitch) || std::abs(yaw) > 360 ||
            std::abs(pitch) > 360)
          throw std::invalid_argument("offset must be finite and within [-360, 360] degrees");
        aimer_.set_offsets_deg(yaw, pitch);
        tools::logger()->info(
          "[live_offsets] applied yaw_offset_deg={:.4f} pitch_offset_deg={:.4f}", yaw, pitch);
      } catch (const std::exception & error) {
        tools::logger()->warn("[live_offsets] rejected packet: {}", error.what());
      }
    }
  }

  auto_aim::Aimer & aimer_;
  int socket_ = -1;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

// Live edits for the vision-free fixed command. Every field of io::Command can
// be changed from the workbench over loopback UDP without restarting the process.
class LiveFixedCommandServer
{
public:
  LiveFixedCommandServer(io::Command initial, int port) : command_(initial)
  {
    if (port <= 0 || port > 65535)
      throw std::invalid_argument("fixed_command_port must be 1..65535");
    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_ < 0) throw std::runtime_error("Cannot create fixed-command UDP socket");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
      const int error = errno;
      ::close(socket_);
      socket_ = -1;
      throw std::runtime_error(
        "Cannot bind fixed-command UDP 127.0.0.1:" + std::to_string(port) + ": " +
        std::strerror(error));
    }
    timeval timeout{};
    timeout.tv_sec = 0;
    timeout.tv_usec = 200000;
    ::setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    thread_ = std::thread([this] { run(); });
    tools::logger()->info("[fixed] live command UDP on 127.0.0.1:{}", port);
  }

  ~LiveFixedCommandServer()
  {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    if (socket_ >= 0) ::close(socket_);
  }

  io::Command snapshot() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return command_;
  }

private:
  static bool read_bool(const nlohmann::json & value, const char * name)
  {
    if (value.is_boolean()) return value.get<bool>();
    if (value.is_number_integer()) return value.get<long long>() != 0;
    throw std::invalid_argument(std::string(name) + " must be a boolean");
  }

  static double read_number(const nlohmann::json & value, const char * name)
  {
    if (!value.is_number() || value.is_boolean())
      throw std::invalid_argument(std::string(name) + " must be a number");
    const auto number = value.get<double>();
    if (!std::isfinite(number)) throw std::invalid_argument(std::string(name) + " must be finite");
    return number;
  }

  void run()
  {
    std::array<char, 1024> buffer{};
    while (!stop_) {
      const auto received = ::recv(socket_, buffer.data(), buffer.size() - 1, 0);
      if (received <= 0) continue;
      try {
        const auto message = nlohmann::json::parse(
          std::string(buffer.data(), static_cast<std::size_t>(received)));
        if (!message.is_object()) throw std::invalid_argument("message must be a JSON object");
        io::Command next;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          next = command_;
        }
        if (message.contains("control"))
          next.control = read_bool(message.at("control"), "control");
        if (message.contains("shoot"))
          next.shoot = read_bool(message.at("shoot"), "shoot");
        if (message.contains("yaw_deg")) {
          const auto yaw_deg = read_number(message.at("yaw_deg"), "yaw_deg");
          if (std::abs(yaw_deg) > 180.0)
            throw std::invalid_argument("yaw_deg must be within [-180, 180]");
          next.yaw = yaw_deg / 57.3;
        }
        if (message.contains("pitch_deg")) {
          const auto pitch_deg = read_number(message.at("pitch_deg"), "pitch_deg");
          if (std::abs(pitch_deg) > 180.0)
            throw std::invalid_argument("pitch_deg must be within [-180, 180]");
          next.pitch = pitch_deg / 57.3;
        }
        if (message.contains("horizon_distance_m"))
          next.horizon_distance = read_number(
            message.at("horizon_distance_m"), "horizon_distance_m");
        if (std::abs(next.yaw * 1e4) > 32767 || std::abs(next.pitch * 1e4) > 32767)
          throw std::invalid_argument("yaw/pitch exceed the CBoard int16 encoding range");
        {
          std::lock_guard<std::mutex> lock(mutex_);
          command_ = next;
        }
        tools::logger()->info(
          "[fixed] live command applied: control={} shoot={} yaw_deg={:.4f} pitch_deg={:.4f} "
          "horizon_distance_m={:.4f}",
          next.control, next.shoot, next.yaw * 57.3, next.pitch * 57.3, next.horizon_distance);
      } catch (const std::exception & error) {
        tools::logger()->warn("[fixed] rejected command packet: {}", error.what());
      }
    }
  }

  mutable std::mutex mutex_;
  io::Command command_;
  int socket_ = -1;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

// Live "开始录制 / 结束录制" from the desktop monitor. The socket thread only
// queues an integer; all SessionRecorder operations happen on the main thread.
class LiveRecordingServer
{
public:
  explicit LiveRecordingServer(int port)
  {
    if (port <= 0 || port > 65535)
      throw std::invalid_argument("recording_control_port must be 1..65535");
    socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (socket_ < 0) throw std::runtime_error("Cannot create recording-control UDP socket");
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(socket_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) {
      const int error = errno;
      ::close(socket_);
      socket_ = -1;
      throw std::runtime_error(
        "Cannot bind recording-control UDP 127.0.0.1:" + std::to_string(port) + ": " +
        std::strerror(error));
    }
    timeval timeout{};
    timeout.tv_sec = 0;
    timeout.tv_usec = 200000;
    ::setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    thread_ = std::thread([this] { run(); });
    tools::logger()->info("[recording] control UDP on 127.0.0.1:{}", port);
  }

  ~LiveRecordingServer()
  {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    if (socket_ >= 0) ::close(socket_);
  }

  int take_request() { return request_.exchange(0); }

private:
  void run()
  {
    std::array<char, 512> buffer{};
    while (!stop_) {
      const auto received = ::recv(socket_, buffer.data(), buffer.size() - 1, 0);
      if (received <= 0) continue;
      try {
        const auto message = json::parse(
          std::string(buffer.data(), static_cast<std::size_t>(received)));
        const auto action = message.at("action").get<std::string>();
        if (action == "start") {
          request_.store(1);
        } else if (action == "stop") {
          request_.store(2);
        } else {
          throw std::invalid_argument("action must be start or stop");
        }
        tools::logger()->info("[recording] UI request: {}", action);
      } catch (const std::exception & error) {
        tools::logger()->warn("[recording] rejected control packet: {}", error.what());
      }
    }
  }

  int socket_ = -1;
  std::atomic<int> request_{0};
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

std::string read_text(const fs::path & path)
{
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("Cannot read " + path.string());
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}
void write_json(const fs::path & path, const json & value)
{
  std::ofstream out(path);
  out << value.dump(2) << '\n';
  if (!out) throw std::runtime_error("Cannot write " + path.string());
}
std::string shell_quote(const std::string & text)
{
  std::string result = "'";
  for (char c : text) result += c == '\'' ? "'\\''" : std::string(1, c);
  return result + "'";
}
std::string command_output(const std::string & command)
{
  std::string output; std::array<char, 4096> buffer{};
  auto * pipe = popen((command + " 2>/dev/null").c_str(), "r");
  if (!pipe) return {};
  while (fgets(buffer.data(), buffer.size(), pipe)) output += buffer.data();
  if (pclose(pipe) != 0) return {};
  while (!output.empty() && (output.back() == '\n' || output.back() == '\r')) output.pop_back();
  return output;
}
json hash_file(const fs::path & path)
{
  auto output = command_output("sha256sum -- " + shell_quote(path.string()));
  if (output.size() < 64) return nullptr;
  return output.substr(0, 64);
}
json yaml_json(const YAML::Node & node)
{
  if (node.IsMap()) {
    json result = json::object();
    for (const auto & pair : node) result[pair.first.as<std::string>()] = yaml_json(pair.second);
    return result;
  }
  if (node.IsSequence()) {
    json result = json::array();
    for (const auto & item : node) result.push_back(yaml_json(item));
    return result;
  }
  if (node.IsNull()) return nullptr;
  auto value = node.as<std::string>();
  auto parsed = json::parse(value, nullptr, false);
  return parsed.is_discarded() ? json(value) : parsed;
}
int64_t monotonic_ns(steady_clock::time_point t = steady_clock::now())
{
  return duration_cast<nanoseconds>(t.time_since_epoch()).count();
}

template <typename Function>
bool log_shutdown_step(const std::string & name, steady_clock::time_point shutdown_start,
                       Function && function, std::string & first_error)
{
  const auto step_start = steady_clock::now();
  const auto thread_id = std::hash<std::thread::id>{}(std::this_thread::get_id());
  tools::logger()->info("[shutdown] event=enter step={} elapsed_steady_ms={} thread_id_hash={}",
                        name, duration<double, std::milli>(step_start - shutdown_start).count(),
                        thread_id);
  try {
    function();
  } catch (const std::exception & error) {
    const auto step_end = steady_clock::now();
    if (first_error.empty()) first_error = name + ": " + error.what();
    tools::logger()->error(
      "[shutdown] event=failed step={} duration_ms={} elapsed_steady_ms={} thread_id_hash={} error={}",
      name, duration<double, std::milli>(step_end - step_start).count(),
      duration<double, std::milli>(step_end - shutdown_start).count(), thread_id, error.what());
    return false;
  } catch (...) {
    const auto step_end = steady_clock::now();
    if (first_error.empty()) first_error = name + ": unknown error";
    tools::logger()->error(
      "[shutdown] event=failed step={} duration_ms={} elapsed_steady_ms={} thread_id_hash={} error=unknown",
      name, duration<double, std::milli>(step_end - step_start).count(),
      duration<double, std::milli>(step_end - shutdown_start).count(), thread_id);
    return false;
  }
  const auto step_end = steady_clock::now();
  tools::logger()->info(
    "[shutdown] event=complete step={} duration_ms={} elapsed_steady_ms={} thread_id_hash={}",
    name, duration<double, std::milli>(step_end - step_start).count(),
    duration<double, std::milli>(step_end - shutdown_start).count(), thread_id);
  return true;
}

// 2026-12-06：候选保存策略（配置 diagnostics_candidates：top2 / top10 / all）。
// 与“检测框顺序”一致：kept 候选按置信度降序并写 detection_index；
// 保存集合 = 全部候选按分数降序的前 N 个（N=0 表示全部），且保证所有 kept 都在集合里；
// 没有成功候选时，只保留被 NMS 刷掉的候选（前 N 个），便于定位“被 NMS 还是其它过滤刷掉”。
// 每帧写 candidates_total（objectness 通过总数）与 candidates_truncated（未保存数）。
void trim_candidates(json & diagnostics, int candidate_limit)
{
  // 每帧都删常量诊断字段，即使该帧一个候选都没有
  for (const auto * key : {"network_output_shape", "output_shape", "candidate_limit"}) {
    diagnostics.erase(key);
  }
  const int total = diagnostics.contains("counts")
    ? diagnostics["counts"].value("objectness_pass", 0) : 0;
  json saved = json::array();
  auto it = diagnostics.find("candidates");
  if (it != diagnostics.end() && it->is_array() && !it->empty()) {
    json all = *it;  // 含 rejected
    std::stable_sort(
      all.begin(), all.end(), [](const json & a, const json & b) {
        return a.value("yolo_score", 0.0) > b.value("yolo_score", 0.0);
      });
    // kept：按分数降序写 detection_index（与 detections 顺序一致）
    json kept = json::array();
    for (const auto & candidate : all) {
      if (candidate.value("status", "") == "kept") kept.push_back(candidate);
    }
    for (std::size_t i = 0; i < kept.size(); ++i) kept[i]["detection_index"] = i;
    if (!kept.empty()) {
      // 候选集合：前 N 个（按分数），再补齐所有 kept
      saved = all;
      if (candidate_limit > 0 && saved.size() > static_cast<std::size_t>(candidate_limit)) {
        saved.erase(saved.begin() + candidate_limit, saved.end());
      }
      for (const auto & candidate : kept) {
        bool present = false;
        for (const auto & item : saved) {
          if (item.value("candidate_index", -1) == candidate.value("candidate_index", -2)) {
            present = true;
            break;
          }
        }
        if (!present) saved.push_back(candidate);
      }
      // 补进去的 kept 也带上 detection_index
      for (auto & item : saved) {
        if (item.value("status", "") != "kept") {
          item["detection_index"] = nullptr;
          continue;
        }
        for (const auto & candidate : kept) {
          if (item.value("candidate_index", -1) == candidate.value("candidate_index", -2)) {
            item["detection_index"] = candidate["detection_index"];
            break;
          }
        }
      }
      std::stable_sort(
        saved.begin(), saved.end(), [](const json & a, const json & b) {
          return a.value("yolo_score", 0.0) > b.value("yolo_score", 0.0);
        });
    } else if (candidate_limit != 0) {
      // 没有成功候选：保留被 NMS 刷掉的候选（前 N 个）
      json nms = json::array();
      for (const auto & candidate : all) {
        if (candidate.value("reason", "") == "nms_suppressed") nms.push_back(candidate);
      }
      if (candidate_limit > 0 && nms.size() > static_cast<std::size_t>(candidate_limit)) {
        nms.erase(nms.begin() + candidate_limit, nms.end());
      }
      for (auto & item : nms) item["detection_index"] = nullptr;
      saved = nms;
    }
  }
  // 精简候选：只留 detection_index / candidate_index / 分数 / 角点 / 框 / 状态 / 原因
  static const std::array<const char *, 8> kCandidateKeys = {
    "candidate_index", "detection_index", "yolo_score", "corners_raw", "corners_refined",
    "bbox_xywh", "status", "reason"};
  json slim = json::array();
  for (const auto & candidate : saved) {
    json item = json::object();
    for (const auto * key : kCandidateKeys) {
      if (candidate.contains(key)) item[key] = candidate.at(key);
    }
    slim.push_back(item);
  }
  diagnostics["candidates"] = slim;
  diagnostics["candidates_recorded"] = slim.size();
  diagnostics["candidates_total"] = total;
  diagnostics["candidates_truncated"] = std::max(0, total - static_cast<int>(slim.size()));
}

json run_following(const std::string &, tools::Exiter &, tools::Recorder &,
                    tools::SessionRecorder &, const std::string &, steady_clock::time_point, int,
                    const std::string &, bool, bool, int, int, bool,
                    const tools::SessionRecorder::Options &, bool);

// Vision-free fixed command path. The YAML block supplies every field of
// io::Command; CBoard::send uses the same CAN encoding as the normal pipeline.
int run_fixed_command_mode(const std::string & config_path, tools::Exiter & exiter)
{
  const auto yaml = YAML::LoadFile(config_path);
  const auto fixed = yaml["fixed_command"];
  const double yaw_deg = fixed["yaw_deg"].as<double>(0.0);
  const double pitch_deg = fixed["pitch_deg"].as<double>(0.0);
  const double horizon_distance_m = fixed["horizon_distance_m"].as<double>(0.0);
  if (!std::isfinite(yaw_deg) || !std::isfinite(pitch_deg) || !std::isfinite(horizon_distance_m))
    throw std::invalid_argument("fixed_command angles and horizon_distance_m must be finite");
  if (std::abs(yaw_deg) > 180.0 || std::abs(pitch_deg) > 180.0)
    throw std::invalid_argument("fixed_command yaw_deg/pitch_deg must be within [-180, 180]");

  io::Command command{};
  command.control = fixed["control"].as<bool>(true);
  command.shoot = fixed["shoot"].as<bool>(false);
  // Keep the same approximate deg -> rad convention as the existing YAML offsets.
  command.yaw = yaw_deg / 57.3;
  command.pitch = pitch_deg / 57.3;
  command.horizon_distance = horizon_distance_m;
  if (std::abs(command.yaw * 1e4) > 32767 || std::abs(command.pitch * 1e4) > 32767)
    throw std::invalid_argument("fixed_command yaw/pitch exceed the CBoard int16 encoding range");

  const bool communication_enabled = yaml["communication_enabled"].as<bool>(false);
  std::unique_ptr<io::CBoard> cboard;
  bool control_ready = false;
  if (communication_enabled) {
    try {
      cboard = std::make_unique<io::CBoard>(config_path);
      control_ready = true;
    } catch (const std::exception & error) {
      tools::logger()->warn("[fixed] CAN/IMU unavailable; fixed command is not sent: {}", error.what());
    }
  } else {
    tools::logger()->warn("[fixed] communication_enabled=false; showing fixed command only (no TX)");
  }

  tools::Plotter plotter("127.0.0.1", 9870, "influx", "vision");
  const int fixed_command_port = yaml["fixed_command_port"].as<int>(9872);
  std::unique_ptr<LiveFixedCommandServer> live_command;
  try {
    live_command = std::make_unique<LiveFixedCommandServer>(command, fixed_command_port);
  } catch (const std::exception & error) {
    tools::logger()->warn("[fixed] live command updates disabled: {}", error.what());
  }
  tools::logger()->info(
    "[fixed] enabled control={} shoot={} yaw_deg={:.4f} pitch_deg={:.4f} "
    "horizon_distance_m={:.4f} control_ready={}",
    command.control, command.shoot, yaw_deg, pitch_deg, horizon_distance_m, control_ready);

  const auto start = steady_clock::now();
  auto last_plot = start;
  auto last_feedback_warning = start;
  while (!exiter.exit()) {
    const auto active_command = live_command ? live_command->snapshot() : command;
    if (cboard) cboard->send(active_command);

    const auto now = steady_clock::now();
    if (duration<double, std::milli>(now - last_plot).count() >= 20) {
      nlohmann::json data;
      data["t"] = duration<double>(now - start).count();
      data["cmd_yaw"] = active_command.yaw * 57.3;
      data["cmd_pitch"] = active_command.pitch * 57.3;
      data["shoot"] = active_command.shoot;
      data["horizon_distance"] = active_command.horizon_distance;
      auto & d = data["debug"];
      d["command_valid"] = active_command.control;
      d["cmd_yaw_rad"] = active_command.yaw;
      d["cmd_pitch_rad"] = active_command.pitch;
      d["shoot_requested"] = active_command.shoot;
      d["horizon_distance_m"] = active_command.horizon_distance;
      d["pre_comp_yaw_rad"] = active_command.yaw;
      d["pre_comp_pitch_rad"] = active_command.pitch;
      d["yaw_offset_deg"] = 0.0;
      d["pitch_offset_deg"] = 0.0;
      d["feedback_valid"] = cboard && cboard->feedback_valid();
      d["fixed_command"] = true;
      plotter.plot(data);
      last_plot = now;
    }
    if (cboard && !cboard->feedback_valid() &&
        duration<double>(now - last_feedback_warning).count() >= 1.0) {
      tools::logger()->warn("[fixed] waiting for valid lower-board feedback; TX is blocked");
      last_feedback_warning = now;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  tools::logger()->info("[fixed] stopped");
  return exiter.signal_number() == SIGINT ? 130 : 0;
}

int recognition_run(const std::string & config_path, cv::CommandLineParser & cli,
                    int argc, char ** argv, tools::Exiter & exiter)
{
  auto yaml = YAML::LoadFile(config_path);
  if (yaml["fixed_command"] && yaml["fixed_command"]["enabled"].as<bool>(false)) {
    if (!cli.check()) { cli.printErrors(); return 2; }
    return run_fixed_command_mode(config_path, exiter);
  }
  const auto video_path = cli.get<std::string>("video");
  const int infer_requests = cli.has("infer-requests") ? cli.get<int>("infer-requests")
    : (yaml["infer_request_count"] ? yaml["infer_request_count"].as<int>() : 1);
  // 旧配置保留原单请求行为。双请求通信须明确开启，回放和纯识别一律不连接下位机。
  const bool communication_enabled = yaml["communication_enabled"]
    ? yaml["communication_enabled"].as<bool>() : infer_requests == 1;
  const bool recognition_only = yaml["recognition_only"] && yaml["recognition_only"].as<bool>();
  // Upper-side aiming must keep working when no lower board is connected.
  // communication_enabled only decides whether CAN is opened and TX is sent.
  const bool control_allowed = video_path.empty() && !recognition_only &&
    !cli.get<bool>("recognition-only");
  const bool communication_requested = communication_enabled && control_allowed;
  const bool dt_gap_reset_enabled = !cli.get<bool>("disable-dt-gap-reset");
  if (!cli.check()) { cli.printErrors(); return 2; }
  if (infer_requests < 1 || infer_requests > 2)
    throw std::invalid_argument("infer-requests must be 1 or 2");
  if (!dt_gap_reset_enabled && communication_requested)
    throw std::invalid_argument("--disable-dt-gap-reset requires communication to be off");
  // 让运行目录和 Session 内的配置快照都反映本次启动参数，原 YAML 不回写。
  yaml["infer_request_count"] = infer_requests;
  yaml["communication_enabled"] = communication_requested;
  yaml["recognition_only"] = !control_allowed;
  tools::logger()->info(
    "[startup] infer_request_count={} min_confidence={} communication_enabled={} upper_aim_enabled={}",
    infer_requests, yaml["min_confidence"].as<double>(), communication_requested, control_allowed);
  // 候选保存策略：top2 / top10（默认）/ all；只影响体测记录，不影响 NMS 与检测结果。
  const std::string candidate_mode = yaml["diagnostics_candidates"].as<std::string>("top10");
  const int candidate_limit = candidate_mode == "all" ? 0
    : (candidate_mode == "top2" ? 2 : 10);
  auto uuid = read_text("/proc/sys/kernel/random/uuid");
  uuid.erase(std::remove(uuid.begin(), uuid.end(), '\n'), uuid.end());
  const auto run_id = fmt::format("{}_{}", duration_cast<milliseconds>(
    system_clock::now().time_since_epoch()).count(), uuid.substr(0,8));
  const fs::path directory = fs::path(yaml["record_root"].as<std::string>("records/runs")) / run_id;
  fs::create_directories(directory);
  const auto frozen_config = directory / "config.yaml";
  {
    std::ofstream out(frozen_config); out << YAML::Dump(yaml);
    if (!out) throw std::runtime_error("Cannot freeze startup configuration");
  }
  std::string record_mode = cli.get<std::string>("record-mode");
  if (record_mode.empty()) record_mode = yaml["record_mode"].as<std::string>("video");

  // 工作台 Session 录制（vision.jsonl + frames.csv + raw_camera.avi + session_info.json），
  // 复用 debug 线 SessionRecorder；结束后自动导出 AutoTuning zip。
  tools::SessionRecorder::Options session_options;
  try {
    session_options = tools::SessionRecorder::options_from_yaml(yaml);
  } catch (const std::exception & error) {
    tools::logger()->error("[recording] invalid session_recording config: {}", error.what());
    session_options.enabled = false;
  }
  const bool manual_session_start = yaml["session_recording"] &&
    yaml["session_recording"]["manual_start"].as<bool>(false);
  auto initial_session_options = session_options;
  if (manual_session_start) initial_session_options.enabled = false;
  tools::SessionRecorder session_recorder(config_path, yaml, initial_session_options);
  tools::logger()->info(
    "Session recording: enabled={} manual_start={} session={}",
    session_recorder.recording_enabled(), manual_session_start, session_recorder.session_id());
  const bool headless = cli.has("headless") ? cli.get<bool>("headless") :
                        yaml["recognition_headless"].as<bool>(false);
  const int max_frames = cli.get<int>("frames");
  if (max_frames < 0) throw std::invalid_argument("frames must be nonnegative");
  const auto run_start = steady_clock::now();
  const auto wall_start = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
  json metadata = {{"schema_version",1}, {"timing_schema_version",3},
    {"run_id",run_id}, {"entry","mt_auto_aim_debug"},
    {"pipeline","merged_multithread_pipeline"}, {"source_kind",video_path.empty() ? "camera" : "video"},
    {"started_wall_unix_ns",wall_start}, {"started_steady_ns",monotonic_ns(run_start)},
    {"clock_note","Host steady and wall anchors are paired at startup; exposure/device clock alignment unavailable"},
    {"config_source",fs::absolute(config_path).string()}, {"config_sha256",hash_file(frozen_config)},
    {"cwd",fs::current_path().string()}, {"command",json::array()},
    {"environment",command_output("uname -a")}, {"opencv_version",CV_VERSION},
    {"git_commit",nullptr}, {"git_status",nullptr},
    {"binary_sha256",hash_file("/proc/" + std::to_string(getpid()) + "/exe")},
    {"effective_parameters",yaml_json(yaml)}, {"models",json::object()}, {"source_sha256",json::object()},
    {"parameter_changes_source","frames.jsonl parameter_change: SDK readback changes only"},
    {"runtime_reload_supported",false},
    {"unavailable", {{"nees","no_ground_truth"}}}};
  for (int i = 0; i < argc; ++i) metadata["command"].push_back(argv[i]);
  metadata["effective_parameters"]["record_mode"] = record_mode;
  metadata["effective_parameters"]["recognition_only"] = !control_allowed;
  metadata["effective_parameters"]["infer_request_count"] = infer_requests;
  metadata["effective_parameters"]["dt_gap_reset_enabled"] = dt_gap_reset_enabled;
  metadata["effective_parameters"]["control_requested"] = control_allowed;
  metadata["effective_parameters"]["communication_requested"] = communication_requested;
  metadata["unavailable"]["device_clock_alignment"] = "unverified";
  metadata["unavailable"]["firmware_execution_ack"] = "not_in_protocol";
  metadata["effective_parameters"]["recognition_headless"] = headless;
  metadata["effective_parameters"]["max_frames"] = max_frames;
  metadata["effective_parameters"]["video_source"] = video_path.empty() ? json(nullptr) : json(video_path);
  metadata["effective_parameters"]["record_queue_capacity"] = yaml["record_queue_capacity"].as<int>(8);
  metadata["effective_parameters"]["record_segment_frames"] = yaml["record_segment_frames"].as<int>(4500);
  metadata["effective_parameters"]["record_fps"] = yaml["record_fps"].as<double>(150);
  metadata["effective_parameters"]["recognition_max_fps"] = yaml["recognition_max_fps"].as<double>(0);
  metadata["effective_parameters"]["record_min_free_mb"] = yaml["record_min_free_mb"].as<double>(256);
  metadata["effective_parameters"]["yolov5_internal"] = {{"objectness_threshold",.7},
    {"nms_iou_threshold",.3}, {"input_shape_nhwc",{1,640,640,3}}, {"padding","top_left_black"}};
  metadata["effective_parameters"]["camera_requested_modes"] = {{"trigger","off"},
    {"exposure_auto","off"}, {"gain_auto","off"}, {"white_balance_auto","continuous"},
    {"requested_frame_rate_hz",150}, {"actual_values","see per-frame SDK readback"}};
  auto commit = command_output("git rev-parse HEAD");
  if (!commit.empty()) {
    metadata["git_commit"] = commit;
    metadata["git_status"] = command_output("git status --porcelain");
    std::ofstream(directory/"source.diff") << command_output("git diff --no-ext-diff HEAD");
  }
  for (const auto & folder : {"src","io","tasks","tools"}) {
    for (const auto & entry : fs::recursive_directory_iterator(folder)) {
      if (!entry.is_regular_file()) continue;
      auto extension = entry.path().extension().string();
      if (extension == ".cpp" || extension == ".hpp" || extension == ".py" ||
          entry.path().filename() == "CMakeLists.txt")
        metadata["source_sha256"][entry.path().generic_string()] = hash_file(entry.path());
    }
  }
  const auto model = yaml[yaml["yolo_name"].as<std::string>() + "_model_path"].as<std::string>();
  for (auto path : {fs::path(model), fs::path(model).replace_extension(".bin"),
                    fs::path(yaml["classify_model"].as<std::string>())}) {
    if (fs::exists(path)) metadata["models"][path.generic_string()] = hash_file(path);
  }
  json previous;
  fs::file_time_type newest = fs::file_time_type::min();
  for (const auto & entry : fs::directory_iterator(directory.parent_path())) {
    auto path = entry.path()/"run.json";
    if (entry.path() == directory || !fs::is_regular_file(path)) continue;
    try {
      auto candidate = json::parse(read_text(path));
      if (candidate.value("pipeline","") == metadata["pipeline"] &&
          candidate.value("source_kind","") == metadata["source_kind"] &&
          candidate.at("models") == metadata["models"] && fs::last_write_time(path) > newest) {
        previous = candidate; newest = fs::last_write_time(path);
      }
    } catch (const std::exception &) {}
  }
  metadata["baseline_run_id"] = previous.is_null() ? json(nullptr) : previous["run_id"];
  metadata["parameter_diff"] = previous.is_null() ? json(nullptr) :
    json::diff(previous.at("effective_parameters"),metadata.at("effective_parameters"));
  metadata["comparison_limit"] = "Same pipeline/model/source kind; scene equality and accuracy require annotations.";
  write_json(directory/"run.json",metadata);
  const auto capacity = yaml["record_queue_capacity"].as<int>(8);
  const auto segment = yaml["record_segment_frames"].as<int>(4500);
  const auto free_mb = yaml["record_min_free_mb"].as<double>(256);
  if (capacity <= 0 || capacity > 256 || segment <= 0 || !std::isfinite(free_mb) || free_mb < 0)
    throw std::invalid_argument("Invalid recording limits");
  tools::Recorder recorder(directory.string(),yaml["record_fps"].as<double>(150),capacity,segment,
                            record_mode,static_cast<uintmax_t>(free_mb*1024*1024));
  tools::logger()->info("Recognition run {} at {}",run_id,directory.string());
  // 单一路径：检测 → PnP → EKF →（有 CAN/IMU）瞄准与发送，全部写入同一份 Session。
  json extra = {{"run_id", run_id}};
  std::string finish_state = "normal";
  std::string failure;
  try {
    extra.update(run_following(frozen_config.string(), exiter, recorder, session_recorder, run_id,
                               run_start, max_frames, video_path, control_allowed, headless,
                               candidate_limit, infer_requests, dt_gap_reset_enabled,
                               session_options, manual_session_start));
  extra["candidate_mode"] = candidate_mode;
  } catch (const std::exception & e) {
    finish_state = "exception";
    failure = e.what();
    tools::logger()->error("Run failed: {}", failure);
  }
  const auto stop_signal = exiter.signal_number();
  if (finish_state == "normal" && stop_signal != 0) finish_state = "interrupted";
  extra["duration_s"] = duration<double>(steady_clock::now() - run_start).count();
  extra["failure"] = failure.empty() ? json(nullptr) : json(failure);
  extra["signal_or_user_stop"] = exiter.exit();
  extra["stop_signal_number"] = stop_signal == 0 ? json(nullptr) : json(stop_signal);
  const std::string stop_reason = stop_signal == SIGINT ? "SIGINT" :
    (stop_signal == SIGTERM ? "SIGTERM" : extra.value("stop_reason", std::string("normal_completion")));
  extra["stop_reason"] = stop_reason;
  const bool session_was_active = session_recorder.recording_active();
  const auto finalization_start = steady_clock::now();
  json recording_status;
  log_shutdown_step("recorder_finish", finalization_start,
                    [&] { recording_status = recorder.finish(finish_state, extra); }, failure);

  // Finish and close the session before optional package/report work.
  json session_result;
  log_shutdown_step("session_writer_flush_close", finalization_start,
                    [&] { session_result = session_recorder.finish(finish_state, extra); }, failure);
  tools::logger()->info("Session {} finished: {}", session_recorder.session_id(),
                        session_result.dump());
  int package_rc = -1;
  int check_rc = -1;
  const bool package_requested = session_was_active && stop_signal != SIGTERM;
  if (session_was_active) {
    const std::string session_dir = session_recorder.directory();
    const std::string check_cmd = "python3 tools/check_session.py " + shell_quote(session_dir);
    log_shutdown_step("session_consistency_check", finalization_start,
                      [&] { check_rc = std::system(check_cmd.c_str()); }, failure);
    // Ctrl+C 是无窗口录制常用的人工停止方式。SIGTERM 只落盘，避免服务停止超时。
    if (package_requested && check_rc == 0) {
      const std::string cal_path = yaml["pnp_calibration"].as<std::string>(config_path);
      const std::string package_cmd = "python3 tools/session_to_package.py --session " +
                                      shell_quote(session_dir) + " --cal " + shell_quote(cal_path) +
                                      " --out auto_runs";
      log_shutdown_step("workbench_package_export", finalization_start,
                        [&] { package_rc = std::system(package_cmd.c_str()); }, failure);
      if (package_rc != 0)
        tools::logger()->error("Package export failed; rerun: {}", package_cmd);
    } else {
      tools::logger()->warn("[shutdown] package skipped: signal={} session_check={} session={}",
                            stop_signal, check_rc, session_dir);
    }
  }
  const auto command = "python3 tools/analyze_recognition.py " + shell_quote(directory.string()) +
                       " --window=10";
  int analysis_result = -1;
  int feedback_status = -1;
  if (stop_signal == 0) {
    log_shutdown_step("recognition_report", finalization_start,
                      [&] { analysis_result = std::system(command.c_str()); }, failure);
    if (extra.value("control_ready", false)) {
      const auto feedback_command = "python3 tools/plot_feedback.py --from-run " +
                                    shell_quote(directory.string()) +
                                    " --output=" + shell_quote((directory / "feedback").string());
      log_shutdown_step("feedback_report", finalization_start,
                        [&] { feedback_status = std::system(feedback_command.c_str()); }, failure);
    } else {
      feedback_status = 0;
    }
  } else {
    tools::logger()->info(
      "[shutdown] event=skipped step=recognition_report reason=signal_stop; run report can be generated offline");
  }
  write_json(directory / "analysis_status.json",
             {{"process_exit_status", analysis_result}, {"report_success", analysis_result == 0},
              {"feedback_report_success", feedback_status == 0},
              {"analysis_skipped", stop_signal != 0},
               {"package_requested", package_requested}, {"package_success", package_rc == 0},
              {"package_exit_status", package_rc}, {"session_check_exit_status", check_rc},
              {"postprocess_skip_reason", stop_signal != 0 ? json("signal_stop") : json(nullptr)}});
  if (stop_signal == 0 && analysis_result != 0)
    tools::logger()->error("Offline report failed; rerun: {}", command);
  tools::logger()->info("Pipeline finished: run {} ({} frames)", run_id,
                        extra.value("processed_frames", 0));
  const bool shutdown_ok = extra.value("shutdown_complete", false) && failure.empty();
  const bool session_init_ok = !session_result.contains("initialization_error");
  const bool session_complete = !session_was_active ||
    (session_result.is_object() && !session_result.contains("status_write_error") &&
     session_result.contains("recording") && session_result["recording"].is_object() &&
     session_result["recording"].value("complete", false) && check_rc == 0);
  const bool session_ok = session_init_ok && session_complete;
  const bool recording_ok = recording_status.is_object() && recording_status.value("errors", 0) == 0 &&
    !recording_status.contains("status_write_error") &&
    session_ok;
  const bool postprocess_ok = (!package_requested || package_rc == 0) &&
    (stop_signal != 0 || (analysis_result == 0 && feedback_status == 0));
  int exit_code = 1;
  if (shutdown_ok && recording_ok && postprocess_ok && finish_state != "exception") {
    exit_code = stop_signal == SIGINT ? 130 : (stop_signal == SIGTERM ? 143 : 0);
  }
  tools::logger()->info(
    "[shutdown] event=process_exit finish_state={} stop_signal={} shutdown_complete={} session_ok={} recording_ok={} postprocess_ok={} exit_code={} thread_id_hash={}",
    finish_state, stop_signal, shutdown_ok, session_ok, recording_ok, postprocess_ok, exit_code,
    std::hash<std::thread::id>{}(std::this_thread::get_id()));
  return exit_code;
}
}  // namespace


namespace
{
json run_following(const std::string & config_path, tools::Exiter & exiter,
                   tools::Recorder & recorder, tools::SessionRecorder & session_recorder,
                   const std::string & run_id, steady_clock::time_point run_start, int max_frames,
                   const std::string & video_path, bool control_allowed, bool headless,
                   int candidate_limit, int infer_requests, bool dt_gap_reset_enabled,
                   const tools::SessionRecorder::Options & session_start_options,
                   bool manual_session_start)
{
  std::optional<tools::Plotter> plotter;

  // 单一路径：相机（或 --video 回放）→ 多线程检测 → PnP → EKF；
  // 只有 CAN/IMU 可用时才接瞄准与发送，其余情况照常录制。
  std::unique_ptr<io::Camera> camera;
  cv::VideoCapture video_source;
  double video_fps = 0.0;
  if (video_path.empty()) {
    // 相机短时无帧（MV_E_NODATA）时不要立刻重启 USB；与 calibration/capture 的容忍时间一致。
    camera = std::make_unique<io::Camera>(config_path, std::chrono::milliseconds(2500));
  } else if (!video_source.open(video_path)) {
    throw std::runtime_error("Cannot open video source: " + video_path);
  } else {
    video_fps = video_source.get(cv::CAP_PROP_FPS);
    tools::logger()->info("[source] video replay {} fps={}", video_path, video_fps);
  }

  const bool communication_requested =
    control_allowed && YAML::LoadFile(config_path)["communication_enabled"].as<bool>(false);
  std::unique_ptr<io::CBoard> cboard;
  bool control_ready = false;
  if (communication_requested) {
    try {
      cboard = std::make_unique<io::CBoard>(config_path);
      control_ready = true;
    } catch (const std::exception & error) {
      tools::logger()->warn(
        "[control] CAN/IMU unavailable; no lower board, upper-side computation continues: {}",
        error.what());
    }
  } else if (control_allowed) {
    tools::logger()->info(
      "[control] communication disabled; upper-side computation only (no CAN TX)");
  }

  const YAML::Node session_config = YAML::LoadFile(config_path);
  std::unique_ptr<LiveRecordingServer> recording_control;
  if (manual_session_start) {
    try {
      const int port = session_config["recording_control_port"].as<int>(9874);
      recording_control = std::make_unique<LiveRecordingServer>(port);
    } catch (const std::exception & error) {
      tools::logger()->warn("[recording] control server unavailable: {}", error.what());
    }
  }

  auto_aim::multithread::MultiThreadDetector detector(config_path, !headless, infer_requests);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver, dt_gap_reset_enabled);
  std::unique_ptr<auto_aim::Aimer> aimer;
  std::unique_ptr<auto_aim::Shooter> shooter;
  std::unique_ptr<auto_aim::multithread::CommandGener> commandgener;
  std::unique_ptr<LiveOffsetServer> live_offsets;
  if (control_allowed) {
    plotter.emplace("127.0.0.1", 9870, "influx", "vision");
    aimer = std::make_unique<auto_aim::Aimer>(config_path);
    shooter = std::make_unique<auto_aim::Shooter>(config_path);
    commandgener = std::make_unique<auto_aim::multithread::CommandGener>(
      *shooter, *aimer, cboard.get(), *plotter, true);
    try {
      const auto port = YAML::LoadFile(config_path)["live_offset_port"].as<int>(9871);
      live_offsets = std::make_unique<LiveOffsetServer>(*aimer, port);
    } catch (const std::exception & error) {
      tools::logger()->warn("[live_offsets] disabled: {}", error.what());
    }
  } else {
    tools::logger()->info("[control] disabled: record detection/PnP/tracker only");
  }

  detector.set_diagnostics(true);
  std::atomic<bool> capture_stop{false}, capture_failed{false}, source_done{false};
  std::exception_ptr capture_error;
  uint64_t capture_id = 0, processed = 0;
  auto processing_start = steady_clock::now();
  auto detect_thread = std::thread([&]() {
    try {
      cv::Mat img; steady_clock::time_point t; json camera_metadata;
      while (!exiter.exit() && !capture_stop) {
        if (camera) {
          if (!camera->read_for(img, t, camera_metadata, 100ms)) continue;
        } else {
          if (!video_source.read(img) || img.empty()) { source_done = true; break; }
          t = steady_clock::now();
          camera_metadata = json{{"source", "video"}, {"video_frame", capture_id}};
        }
        detector.push_frame(img, t, capture_id++, camera_metadata);
      }
    } catch (...) { capture_error=std::current_exception(); capture_failed=true; }
  });

  auto mode = io::Mode::idle;
  auto last_mode = io::Mode::idle;
  std::string stop_reason = "unclassified";
  steady_clock::time_point last_imu_warning{};
  steady_clock::time_point shutdown_start{}, shutdown_end{};
  std::string shutdown_failure;
  bool shutdown_complete = false;
  auto shutdown_pipeline = [&]() {
    shutdown_start = steady_clock::now();
    std::string first_error;
    log_shutdown_step("capture_stop_request", shutdown_start,
                      [&] { capture_stop = true; }, first_error);
    log_shutdown_step("detect_thread_join", shutdown_start,
                      [&] { if (detect_thread.joinable()) detect_thread.join(); }, first_error);
    log_shutdown_step("camera_stop_and_sdk_release", shutdown_start,
                      [&] { if (camera) camera->stop(); }, first_error);
    log_shutdown_step("detector_shutdown_and_request_wait", shutdown_start,
                      [&] {
                        detector.shutdown();
                        if (!detector.diagnostics().at("shutdown_complete").get<bool>())
                          throw std::runtime_error("detector left an unresolved inference request");
                      }, first_error);
    log_shutdown_step("video_source_release", shutdown_start,
                      [&] { video_source.release(); }, first_error);
    log_shutdown_step("opencv_window_cleanup", shutdown_start,
                      [&] { if (!headless) cv::destroyAllWindows(); }, first_error);
    shutdown_end = steady_clock::now();
    shutdown_failure = first_error;
    shutdown_complete = first_error.empty();
    tools::logger()->info(
      "[shutdown] event=pipeline_complete duration_ms={} complete={} error={} thread_id_hash={}",
      duration<double, std::milli>(shutdown_end - shutdown_start).count(), shutdown_complete,
      shutdown_failure.empty() ? "none" : shutdown_failure,
      std::hash<std::thread::id>{}(std::this_thread::get_id()));
  };

  try {
  while (true) {
    if (exiter.exit()) { stop_reason = "signal"; break; }
    if (recording_control) {
      const int request = recording_control->take_request();
      if (request == 1) {
        if (session_recorder.recording_active()) {
          tools::logger()->warn("[recording] start ignored: a session is already active");
        } else {
          try {
            auto options = session_start_options;
            options.enabled = true;
            session_recorder.start(config_path, session_config, options);
            if (session_recorder.recording_active())
              tools::logger()->info(
                "[recording] session started from UI: {}", session_recorder.session_id());
            else
              tools::logger()->error(
                "[recording] start failed: {}", session_recorder.initialization_error());
          } catch (const std::exception & error) {
            tools::logger()->error("[recording] start failed: {}", error.what());
          }
        }
      } else if (request == 2) {
        if (!session_recorder.recording_active()) {
          tools::logger()->warn("[recording] stop ignored: no active session");
        } else {
          const std::string sid = session_recorder.session_id();
          try {
            const auto result = session_recorder.finish(
              "interrupted", json{{"run_id", run_id}, {"stop_reason", "ui_stop"}});
            tools::logger()->info(
              "[recording] session {} stopped from UI: {}", sid, result.dump());
          } catch (const std::exception & error) {
            tools::logger()->error("[recording] stop failed: {}", error.what());
          }
        }
      }
    }
    if (max_frames > 0 && processed >= static_cast<uint64_t>(max_frames)) {
      stop_reason = "frame_limit";
      break;
    }
    auto t0 = std::chrono::steady_clock::now();
    /// 自瞄核心逻辑
    auto_aim::multithread::MultiThreadDetector::DebugFrame captured;
    if (!detector.read_frame(captured,100ms)) {
      if (capture_failed) std::rethrow_exception(capture_error);
      if (source_done) { stop_reason = "source_eof"; break; }
      continue;
    }
    const auto detector_result_delivered = steady_clock::now();
    const auto main_image_clone_start = steady_clock::now();
    auto img = captured.image.clone();
    const auto main_image_clone_end = steady_clock::now();
    const auto t_read = main_image_clone_end;
    auto armors = captured.armors;
    const auto detected_armors = armors;
    const auto t = captured.timestamp;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    bool imu_used = false;
    if (cboard) {
      mode = cboard->mode.load();
      if (last_mode != mode) {
        tools::logger()->info("Switch to {}", io::MODES[mode]);
        last_mode = mode;
      }
      if (cboard->feedback_valid()) {
        try {
          q = cboard->imu_at(t - 1ms);
          imu_used = true;
        } catch (const std::exception & error) {
          const auto now = steady_clock::now();
          if (last_imu_warning == steady_clock::time_point{} ||
              now - last_imu_warning >= 1s) {
            tools::logger()->warn(
              "[control] lower-board feedback unavailable; upper-side pose uses identity: {}",
              error.what());
            last_imu_warning = now;
          }
        }
      }
    }

    solver.set_R_gimbal2world(q);

    Eigen::Vector3d ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    const auto t_track_start = std::chrono::steady_clock::now();
    auto targets = tracker.track(armors, t);
    const auto t_track_end = std::chrono::steady_clock::now();
    const auto tracker_observation_source = tracker.observation_source();
    const auto tracker_dt_seconds = tracker.last_dt_seconds();

    const auto t_command_start = std::chrono::steady_clock::now();
    // 跟踪失效（lost/detecting/switching/temp_lost）时保持当前云台姿态：
    // 传空目标让 Aimer 返回 control=false 且不开火，下位机维持上一姿态。
    std::list<auto_aim::Target> command_targets;
    if (tracker.state() == "tracking") command_targets = targets;
    const bool fresh_observation =
      tracker.state() == "tracking" &&
      std::string(tracker_observation_source) == "current_observation";
    if (commandgener)
      commandgener->push(
        command_targets, t, cboard ? cboard->bullet_speed.load() : 0.0, ypr, fresh_observation);
    const auto t_command_end = std::chrono::steady_clock::now();

    // 每个检测框都解一次 PnP：xyz_in_camera / xyz_in_gimbal / ypr / 重投影角点，
    // 由录制器直接写进 vision.jsonl，工作台只读、不再离线重算。
    json pnp_detections = json::array();
    const auto t_solve_start = std::chrono::steady_clock::now();
    for (auto & armor : armors) {
      solver.solve(armor);
      json corners = json::array();
      for (const auto & point : armor.reprojected_corners) corners.push_back({point.x, point.y});
      const auto index = static_cast<int>(pnp_detections.size());
      pnp_detections.push_back({
        {"index", index},
        {"name", auto_aim::ARMOR_NAMES.at(armor.name)},
        {"type", auto_aim::ARMOR_TYPES.at(armor.type)},
        {"valid", armor.pnp_ok},
        {"error_px", armor.pnp_ok ? json(armor.reprojection_error_px) : json(nullptr)},
        {"xyz_in_camera_m", {armor.xyz_in_camera[0], armor.xyz_in_camera[1], armor.xyz_in_camera[2]}},
        {"xyz_in_gimbal_m", {armor.xyz_in_gimbal[0], armor.xyz_in_gimbal[1], armor.xyz_in_gimbal[2]}},
        {"ypr_in_gimbal_rad", {armor.ypr_in_gimbal[0], armor.ypr_in_gimbal[1], armor.ypr_in_gimbal[2]}},
        {"yaw_raw_rad", armor.yaw_raw},
        {"yaw_world_rad", armor.ypr_in_world[0]},
        {"reprojected_corners_xy", corners}});
    }
    const auto t_solve_end = std::chrono::steady_clock::now();
    json pnp = {{"source", "recorder"},
                {"model", {{"lightbar_m", 0.056}, {"small_w_m", 0.135}, {"big_w_m", 0.230}}},
                {"detections", pnp_detections}};
    pnp["detection"] = pnp_detections.empty() ? json(nullptr) : pnp_detections.front();
    const auto main_result_ready = std::max({t_solve_end, t_track_end, t_command_end});

    /// debug
    tools::draw_text(img, fmt::format("[{}]", tracker.state()), {10, 30}, {255, 255, 255});

    nlohmann::json data;
    data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

    // 装甲板原始观测数据
    data["armor_num"] = armors.size();
    data["debug"]["recording_active"] = session_recorder.recording_active();
    data["debug"]["detected_armor_count"] = armors.size();
    data["debug"]["target_valid"] = !targets.empty();
    data["debug"]["target_valid_semantics"] = "tracker_output_present_legacy";
    data["debug"]["target_observation_source"] = tracker_observation_source;
    data["debug"]["target_current_observation_valid"] =
      !targets.empty() && std::string(tracker_observation_source) == "current_observation";
    data["debug"]["tracker_dt_s"] = tracker_dt_seconds ? json(*tracker_dt_seconds) : json(nullptr);
    data["debug"]["dt_gap_reset_enabled"] = dt_gap_reset_enabled;
    data["debug"]["prediction_displayed"] =
      !targets.empty() && std::string(tracker_observation_source) == "prediction_only";
    data["debug"]["image_age_s"] = tools::delta_time(std::chrono::steady_clock::now(), t);
    if (!armors.empty()) {
      auto min_x = 1e10;
      auto * armor = &armors.front();
      for (auto & a : armors) {
        if (a.center.x < min_x) {
          min_x = a.center.x;
          armor = &a;
        }
      }  //always left
      data["armor_x"] = armor->xyz_in_world[0];
      data["armor_y"] = armor->xyz_in_world[1];
      data["armor_yaw"] = armor->ypr_in_world[0] * 57.3;
      data["armor_yaw_raw"] = armor->yaw_raw * 57.3;
    }

    // Tracker 只保留敌方检测；青色为本帧原图坐标中的检测四角点。
    for (const auto & armor : armors) tools::draw_points(img, armor.points, {255, 255, 0});

    std::optional<auto_aim::multithread::CommandGener::DebugSnapshot> snapshot;
    if (commandgener) snapshot = commandgener->latest_debug();
    if (snapshot) {
      data["debug"]["result_age_s"] =
        tools::delta_time(std::chrono::steady_clock::now(), snapshot->generated_time);
      data["debug"]["result_frame_gap_s"] = tools::delta_time(t, snapshot->aim.image_time);
      data["debug"]["aim_status"] = snapshot->aim.status;
      data["debug"]["center_aim"] = snapshot->aim.center_aim;
      data["debug"]["precise_armor_id"] = snapshot->fire.armor_id;
      data["debug"]["precise_nearest_armor_id"] = snapshot->fire.nearest_armor_id;
      data["debug"]["precise_last_fired_armor_id"] = snapshot->fire.last_fired_armor_id;
      data["debug"]["precise_converged"] = snapshot->fire.converged;
      data["debug"]["precise_aligned"] = snapshot->fire.aligned;
      data["debug"]["precise_already_fired"] = snapshot->fire.already_fired;
      data["debug"]["precise_settled"] = snapshot->fire.settled;
      data["debug"]["precise_command_stable"] = snapshot->fire.command_stable;
      data["debug"]["precise_gimbal_ready"] = snapshot->fire.gimbal_ready;
      data["debug"]["precise_ready"] = snapshot->fire.ready;
      data["debug"]["precise_fired_this_cycle"] = snapshot->fire.fired;
      data["debug"]["precise_interval_blocked"] = snapshot->fire.interval_blocked;
      data["debug"]["precise_min_fire_interval_s"] = snapshot->fire.min_fire_interval_s;
      data["debug"]["precise_since_last_fire_s"] = snapshot->fire.since_last_fire_s;
      data["debug"]["precise_alignment_error_deg"] = snapshot->fire.alignment_error_rad * 57.3;
      data["debug"]["precise_alignment_tolerance_deg"] =
        snapshot->fire.alignment_tolerance_rad * 57.3;
      data["debug"]["precise_z_error_m"] = snapshot->fire.z_error_m;
      data["debug"]["precise_center_age_s"] = snapshot->fire.center_age_s;
      data["debug"]["precise_predicted_hit_latency_s"] =
        snapshot->fire.predicted_hit_latency_s;
      data["debug"]["precise_command_yaw_delta_deg"] =
        snapshot->fire.command_yaw_delta_rad * 57.3;
      data["debug"]["precise_command_pitch_delta_deg"] =
        snapshot->fire.command_pitch_delta_rad * 57.3;
      data["debug"]["precise_gimbal_yaw_error_deg"] =
        snapshot->fire.gimbal_yaw_error_rad * 57.3;
      data["debug"]["precise_gimbal_pitch_error_deg"] =
        snapshot->fire.gimbal_pitch_error_rad * 57.3;
    }
    if (!targets.empty()) {
      auto target = targets.front();

      // 当前帧 Tracker 状态：检测命中后更新，暂丢时仅预测；含不可见装甲板。
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // 命令线程的瞄点属于未来时刻；只显示与本帧及本目标接近的完整快照。
      if (snapshot) {
        const double frame_gap = tools::delta_time(t, snapshot->aim.image_time);
        const double result_age = tools::delta_time(std::chrono::steady_clock::now(), snapshot->generated_time);
        bool show_prediction = snapshot->has_target && snapshot->point.valid &&
          snapshot->target_name == target.name && std::abs(frame_gap) < 0.05 && result_age < 0.1;
        data["debug"]["prediction_displayed"] = show_prediction;
        if (show_prediction) {
          const auto & aim_xyza = snapshot->point.xyza;
          if (snapshot->aim.center_aim) {
            // 中心瞄准时红色标记表示目标旋转中心，不再伪装成一块装甲板。
            auto image_points = solver.world2pixel(
              {cv::Point3f(aim_xyza.x(), aim_xyza.y(), aim_xyza.z())});
            for (const auto & point : image_points) cv::circle(img, point, 10, {0, 0, 255}, 3);
          } else {
            auto image_points = solver.reproject_armor(
              aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
            tools::draw_points(img, image_points, {0, 0, 255});
          }
          data["debug"]["prediction_from_image_s"] =
            tools::delta_time(snapshot->aim.prediction_time, snapshot->aim.image_time);
        }
      }

      // 观测器内部数据
      Eigen::VectorXd x = target.ekf_x();
      data["x"] = x[0];
      data["vx"] = x[1];
      data["y"] = x[2];
      data["vy"] = x[3];
      data["z"] = x[4];
      data["vz"] = x[5];
      data["a"] = x[6] * 57.3;
      data["w"] = x[7];
      data["r"] = x[8];
      data["l"] = x[9];
      data["h"] = x[10];
      data["last_id"] = target.last_id;
      data["debug"]["target_state_age_s"] =
        tools::delta_time(std::chrono::steady_clock::now(), target.timestamp());

      // 卡方检验数据
      data["residual_yaw"] = target.ekf().data.at("residual_yaw");
      data["residual_pitch"] = target.ekf().data.at("residual_pitch");
      data["residual_distance"] = target.ekf().data.at("residual_distance");
      data["residual_angle"] = target.ekf().data.at("residual_angle");
      data["nis"] = target.ekf().data.at("nis");
      data["nees"] = nullptr;
      data["nis_fail"] = target.ekf().data.at("nis_fail");
      data["nees_fail"] = nullptr;
      data["recent_nis_failures"] = target.ekf().data.at("recent_nis_failures");

      // 2026-12-06：补齐跟踪的调参字段（2026-12-07 确认口径）
      json model_armors = json::array();
      for (std::size_t i = 0; i < armor_xyza_list.size(); ++i) {
        const auto & xyza = armor_xyza_list[i];
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        json model_corners = json::array();
        for (const auto & point : image_points) model_corners.push_back({point.x, point.y});
        model_armors.push_back({{"model_armor_id", static_cast<int>(i)},
          {"xyza_in_world", {xyza[0], xyza[1], xyza[2], xyza[3]}},
          {"corners_xy", model_corners}});
      }
      json p_diag = json::array();
      for (int i = 0; i < target.ekf().P.rows(); ++i) p_diag.push_back(target.ekf().P(i, i));
      data["target"] = {
        {"name", auto_aim::ARMOR_NAMES.at(target.name)},
        {"type", auto_aim::ARMOR_TYPES.at(target.armor_type)},
        {"last_id", target.last_id},
        {"jumped", target.jumped},
        {"isinit", target.isinit},
        {"state_timestamp_ns", monotonic_ns(target.timestamp())},
        {"center_xyz_in_world_m", {x[0], x[2], x[4]}},
        {"center_velocity_world_mps", {x[1], x[3], x[5]}},
        {"model_armors", model_armors}};
      data["ekf_P_diag"] = p_diag;
    }

    data["state"] = tracker.state();
    data["target_count"] = targets.size();

    // 云台响应情况
    data["gimbal_yaw"] = ypr[0] * 57.3;
    data["gimbal_pitch"] = ypr[1] * 57.3;
    // 没有下位机时弹速为空（0 会被误当成真实弹速）
    data["bullet_speed"] = cboard ? json(cboard->bullet_speed.load()) : json(nullptr);

    tools::draw_text(img, "cyan: detected  green: current model (all plates)  red: future aim", {10, 60}, {255, 255, 255});

    // 2026-12-06：每帧只保留一个候选（最终留下来的那个）。没有成功候选时，
    // 只有“被 NMS 刷掉”才保留分数最高的那个，用来区分是 NMS 还是其它过滤把框刷掉的。
    json diagnostics = captured.detector_diagnostics;
    trim_candidates(diagnostics, candidate_limit);

    auto json_field = [](const json & object, const char * key) -> json {
      return object.is_object() && object.contains(key) ? object.at(key) : json(nullptr);
    };
    auto interval_ms = [&](const json & object, const char * begin_key, const char * end_key) -> json {
      const auto begin = json_field(object, begin_key);
      const auto end = json_field(object, end_key);
      if (!begin.is_number_integer() || !end.is_number_integer()) return nullptr;
      const auto begin_ns = begin.get<int64_t>();
      const auto end_ns = end.get<int64_t>();
      if (end_ns < begin_ns) return nullptr;
      return duration<double, std::milli>(std::chrono::nanoseconds(end_ns - begin_ns)).count();
    };
    const auto camera_queue_wait_ms = interval_ms(
      captured.camera_metadata, "camera_queue_enqueue_steady_ns", "camera_queue_dequeue_steady_ns");
    const auto camera_sdk_get_wait_ms = interval_ms(
      captured.camera_metadata, "sdk_get_image_buffer_start_steady_ns",
      "sdk_get_image_buffer_return_steady_ns");
    const auto camera_conversion_ms = interval_ms(
      captured.camera_metadata, "camera_conversion_start_steady_ns",
      "camera_conversion_end_steady_ns");
    const auto detector_pending_wait_ms = json_field(diagnostics, "pending_wait_ms");
    const auto detector_inference_elapsed_ms = json_field(
      diagnostics["timing_ms"], "async_submission_to_wait_completion");

    json logged = {{"frame_id",captured.frame_id},
      {"timing_schema_version",3},
      {"time_s",duration<double>(t-run_start).count()},
      {"timestamps",{{"capture_timestamp_ns",monotonic_ns(t)},
        {"process_timestamp_ns",monotonic_ns(steady_clock::now())},
        {"detector_result_delivered_steady_ns",monotonic_ns(detector_result_delivered)},
        {"main_image_clone_start_steady_ns",monotonic_ns(main_image_clone_start)},
        {"main_image_clone_end_steady_ns",monotonic_ns(main_image_clone_end)},
        {"main_result_ready_steady_ns",monotonic_ns(main_result_ready)},
        {"pnp_start_steady_ns",monotonic_ns(t_solve_start)},
        {"pnp_end_steady_ns",monotonic_ns(t_solve_end)},
        {"tracker_start_steady_ns",monotonic_ns(t_track_start)},
        {"tracker_end_steady_ns",monotonic_ns(t_track_end)},
        {"command_start_steady_ns",monotonic_ns(t_command_start)},
        {"command_end_steady_ns",monotonic_ns(t_command_end)}}},
      {"camera",captured.camera_metadata},{"detector",diagnostics},
      {"detections",json::array()},
      {"timings_ms",{
        // Keep queue_wait as the historical read_frame call duration for session compatibility.
        {"queue_wait",duration<double,std::milli>(t_read-t0).count()},
        {"read_frame_call",duration<double,std::milli>(t_read-t0).count()},
        {"camera_sdk_get_wait",camera_sdk_get_wait_ms},
        {"camera_conversion",camera_conversion_ms},
        {"camera_queue_wait",camera_queue_wait_ms},
        {"detector_pending_wait",detector_pending_wait_ms},
        {"detector_image_clone",json_field(diagnostics["timing_ms"], "image_clone")},
        {"preprocess",json_field(diagnostics["timing_ms"], "preprocess")},
        {"request_input_setup",json_field(diagnostics["timing_ms"], "input_tensor_setup")},
        {"start_async_call",json_field(diagnostics["timing_ms"], "start_async_call")},
        {"inference_submit_to_complete",detector_inference_elapsed_ms},
        {"model_inference",nullptr},
        {"runtime_wait_after_start_return",json_field(diagnostics["timing_ms"], "runtime_wait_after_start_return")},
        {"postprocess",json_field(diagnostics["timing_ms"], "postprocess")},
        {"image_age_at_detector_result_ms",duration<double,std::milli>(detector_result_delivered-t).count()},
        {"image_age_at_main_result_ready_ms",duration<double,std::milli>(main_result_ready-t).count()},
        {"main_image_clone",duration<double,std::milli>(main_image_clone_end-main_image_clone_start).count()},
        {"image_age_at_inference_complete",json_field(diagnostics, "frame_age_at_inference_complete_ms")},
        {"frame_age",duration<double,std::milli>(t_read-t).count()},
        {"pnp",duration<double,std::milli>(t_solve_end-t_solve_start).count()},
        {"track",duration<double,std::milli>(t_track_end-t_track_start).count()},
        {"command",duration<double,std::milli>(t_command_end-t_command_start).count()},
        {"loop",duration<double,std::milli>(steady_clock::now()-t0).count()},
        {"image_age",duration<double,std::milli>(steady_clock::now()-t).count()}}},
      {"tracker",data},{"pnp",pnp},
      {"communication",cboard ? cboard->status() : json(nullptr)},
      {"communication_snapshot_observed_host_ns",monotonic_ns()},
      {"imu",imu_used ? json({{"used_quaternion_wxyz",{q.w(),q.x(),q.y(),q.z()}},
        {"ypr_rad",{ypr[0],ypr[1],ypr[2]}},
        {"requested_host_steady_ns",monotonic_ns(t-1ms)},
        {"clock_alignment","host_receipt_interpolation_not_verified_exposure_alignment"}})
        : json(nullptr)}};
    logged["timestamps"]["device_timestamp_raw"] = json_field(captured.camera_metadata, "device_timestamp_raw");
    logged["timestamps"]["device_timestamp_unit"] = json_field(captured.camera_metadata, "device_timestamp_unit");
    logged["timestamps"]["capture_time_steady_ns"] = json_field(captured.camera_metadata, "capture_time_steady_ns");
    logged["timestamps"]["host_receive_steady_ns"] = json_field(diagnostics, "host_receive_steady_ns");
    logged["timestamps"]["camera_queue_enqueue_steady_ns"] =
      json_field(captured.camera_metadata, "camera_queue_enqueue_steady_ns");
    logged["timestamps"]["camera_queue_dequeue_steady_ns"] =
      json_field(captured.camera_metadata, "camera_queue_dequeue_steady_ns");
    for (const auto * key : {"push_received_steady_ns", "image_clone_start_steady_ns",
                             "image_clone_end_steady_ns", "pending_enqueue_steady_ns",
                             "pending_dequeue_steady_ns",
                             "preprocess_start_steady_ns", "preprocess_end_steady_ns",
                             "request_input_setup_start_steady_ns",
                             "request_input_setup_complete_steady_ns",
                             "inference_start_steady_ns", "start_async_call_start_steady_ns",
                             "async_start_return_steady_ns",
                             "inference_complete_steady_ns", "postprocess_start_steady_ns",
                             "postprocess_end_steady_ns", "detector_result_ready_steady_ns"})
      logged["timestamps"][key] = json_field(diagnostics, key);
    for (const auto * key : {"sdk_get_image_buffer_start_steady_ns",
                             "sdk_get_image_buffer_return_steady_ns",
                             "camera_conversion_start_steady_ns",
                             "camera_conversion_end_steady_ns",
                             "camera_queue_enqueue_attempt_steady_ns"})
      logged["timestamps"][key] = json_field(captured.camera_metadata, key);
    logged["timestamps"]["host_clock"] = "std::chrono::steady_clock";
    logged["timestamps"]["device_clock_alignment"] = json_field(captured.camera_metadata, "clock_alignment");
    // 瞄准调试（只有接上 CAN/IMU、开了决策线程时才有）
    if (snapshot) {
      const auto & aim_debug = snapshot->aim;
      json aimer_block = {
        {"status", aim_debug.status},
        {"raw_bullet_speed_mps", aim_debug.raw_bullet_speed},
        {"used_bullet_speed_mps", aim_debug.used_bullet_speed},
        {"speed_fallback", aim_debug.speed_fallback},
        {"delay_s", aim_debug.delay_s},
        {"fly_time_s", aim_debug.fly_time_s},
        {"high_speed_branch", aim_debug.high_speed_branch},
        {"image_time_ns", monotonic_ns(aim_debug.image_time)},
        {"prediction_time_ns", monotonic_ns(aim_debug.prediction_time)}};
      aimer_block["selected_plate"] = snapshot->point.valid
        ? json{{"xyza", {snapshot->point.xyza[0], snapshot->point.xyza[1],
                          snapshot->point.xyza[2], snapshot->point.xyza[3]}}}
        : json(nullptr);
      logged["aimer"] = aimer_block;
    } else {
      logged["aimer"] = nullptr;
    }
    for (const auto & armor : detected_armors) {
      json corners=json::array();
      for (auto point : armor.points) corners.push_back({point.x,point.y});
      const auto box=cv::boundingRect(armor.points);
      logged["detections"].push_back({{"name",auto_aim::ARMOR_NAMES.at(armor.name)},
        {"color",auto_aim::COLORS.at(armor.color)},{"type",auto_aim::ARMOR_TYPES.at(armor.type)},
        {"yolo_score",armor.confidence},{"corners_xy",corners},
        {"center_xy",{armor.center.x,armor.center.y}},
        {"bbox_xywh",{box.x,box.y,box.width,box.height}}});
    }
    if (snapshot) {
      logged["command_snapshot"]={{"generated_host_steady_ns",monotonic_ns(snapshot->generated_time)},
        {"image_host_steady_ns",monotonic_ns(snapshot->aim.image_time)},
        {"has_target",snapshot->has_target},{"control",snapshot->command.control},
        {"shoot",snapshot->command.shoot},{"yaw_rad",snapshot->command.yaw},
        {"pitch_rad",snapshot->command.pitch},
        {"horizon_distance_m",snapshot->command.horizon_distance}};
      if (shooter) {
        logged["command_snapshot"]["judge_distance_m"] = shooter->judge_distance();
        logged["command_snapshot"]["first_tolerance"] = shooter->first_tolerance();
        logged["command_snapshot"]["second_tolerance"] = shooter->second_tolerance();
      }
    } else logged["command_snapshot"]=nullptr;

    // 工作台 Session：每帧写 vision.jsonl / frames.csv / 视频（含上面算好的 pnp 块）。
    if (session_recorder.recording_active()) {
      json session_frame = logged;
      session_frame["image"] = {{"width", img.cols}, {"height", img.rows},
                                {"channels", img.channels()}, {"encoding", "BGR8"},
                                {"is_raw", true}};
      // 时间戳只取一次：CSV 与 JSONL 必须逐位一致（check_session 会逐帧比对）。
      const auto capture_ns = monotonic_ns(t);
      const auto process_ns = monotonic_ns(steady_clock::now());
      session_frame["timestamps"]["capture_timestamp_ns"] = capture_ns;
      session_frame["timestamps"]["process_timestamp_ns"] = process_ns;
      tools::FrameMeta session_meta;
      session_meta.frame_id = captured.frame_id;
      session_meta.capture_timestamp_ns = capture_ns;
      session_meta.process_timestamp_ns = process_ns;
      session_meta.width = img.cols;
      session_meta.height = img.rows;
      session_meta.detect_ok = !armors.empty();
      session_meta.armor_count = static_cast<int>(armors.size());
      session_meta.target_valid = !targets.empty();
      session_meta.process_ms = duration<double, std::milli>(steady_clock::now() - t0).count();
      session_meta.source_kind = camera ? "camera" : "video";
      // img 已绘制调试标注。captured.image 是检测器交付的未标注原图，队列持有其引用。
      session_recorder.record_frame(captured.image, session_meta, std::move(session_frame));
    }

    // tools::Recorder（run 目录下的诊断帧）要求每帧带 run_id；Session 的 vision.jsonl 不带。
    logged["run_id"] = run_id;
    recorder.record_frame(captured.image,std::move(logged));
    ++processed;

    if (plotter) plotter->plot(data);

    if (!headless) {
      cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
      cv::imshow("reprojection", img);
      auto key = cv::waitKey(1);
      if (key == 'q') { stop_reason = "user_quit"; break; }
    }
  }

  }
  catch (...) {
    stop_reason = "exception";
    const auto processing_error = std::current_exception();
    shutdown_pipeline();
    if (!shutdown_failure.empty())
      tools::logger()->error("[shutdown] cleanup after processing exception: {}", shutdown_failure);
    std::rethrow_exception(processing_error);
  }
  const auto processing_end = steady_clock::now();
  shutdown_pipeline();
  if (!shutdown_complete)
    throw std::runtime_error("Pipeline shutdown failed: " + shutdown_failure);
  const auto processing_duration_s = duration<double>(processing_end - processing_start).count();
  const auto camera_stats = camera ? camera->diagnostics() : json(nullptr);
  const auto detector_stats = detector.diagnostics();
  return {{"processed_frames",processed},
    {"control_ready",control_ready},
    {"upper_ready",control_allowed},
    {"source_kind",camera ? "camera" : "video"},
    {"camera_stats",camera_stats},
    {"detector_stats",detector_stats},
    {"processing_duration_s",processing_duration_s},
    {"processing_fps",processed/std::max(1e-9,processing_duration_s)},
    {"stop_reason",stop_reason}, {"shutdown_complete",shutdown_complete},
    {"shutdown_error",shutdown_failure.empty() ? json(nullptr) : json(shutdown_failure)},
    {"shutdown_start_steady_ns",monotonic_ns(shutdown_start)},
    {"shutdown_end_steady_ns",monotonic_ns(shutdown_end)},
    {"shutdown_duration_ms",duration<double,std::milli>(shutdown_end-shutdown_start).count()},
    {"shooting_enabled",control_ready &&
      YAML::LoadFile(config_path)["auto_fire"].as<bool>(false)},
    {"window",headless ? "none" : "reprojection"}};


}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  if (!cli.check()) { cli.printErrors(); return 2; }
  return recognition_run(config_path,cli,argc,argv,exiter);
}
