#include <fmt/core.h>

#include <chrono>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sys/resource.h>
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
  "{@config-path   | configs/standard4.yaml | yaml config path }"
  "{recognition-only | false | force camera/detection-only mode }"
  "{video | | offline recognition source video }"
  "{frames | 0 | maximum processed frames; 0 unlimited }"
  "{headless | false | disable display }"
  "{record-mode | | off, log, or video; default from yaml }";

using namespace std::chrono;

namespace
{
using json = nlohmann::json;
namespace fs = std::filesystem;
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

json run_following(const std::string &, tools::Exiter &, tools::Recorder &,
                   const std::string &, steady_clock::time_point, int);

int recognition_run(const std::string & config_path, cv::CommandLineParser & cli,
                    int argc, char ** argv, tools::Exiter & exiter)
{
  auto yaml = YAML::LoadFile(config_path);
  const bool following = !cli.get<bool>("recognition-only") && !yaml["recognition_only"].as<bool>(false);
  if (following && !cli.get<std::string>("video").empty())
    throw std::invalid_argument("Use --recognition-only=true for offline video replay");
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
  tools::SessionRecorder session_recorder(config_path, yaml, session_options);
  tools::logger()->info("Session recording: enabled={} session={}", session_recorder.recording_enabled(),
                        session_recorder.session_id());
  const auto video_path = cli.get<std::string>("video");
  const bool headless = cli.has("headless") ? cli.get<bool>("headless") :
                        yaml["recognition_headless"].as<bool>(false);
  const int max_frames = cli.get<int>("frames");
  if (max_frames < 0) throw std::invalid_argument("frames must be nonnegative");
  const auto run_start = steady_clock::now();
  const auto wall_start = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
  json metadata = {{"schema_version",1}, {"run_id",run_id}, {"entry","mt_auto_aim_debug"},
    {"pipeline",following ? "existing_multithread_follow_observed" : "recognition_only_synchronous_yolo"}, {"source_kind",video_path.empty() ? "camera" : "video"},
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
    {"unavailable", {{"pnp","recognition_only"}, {"tracker","recognition_only"},
      {"imu","recognition_only"}, {"control","recognition_only"}, {"nees","no_ground_truth"}}}};
  for (int i = 0; i < argc; ++i) metadata["command"].push_back(argv[i]);
  metadata["effective_parameters"]["record_mode"] = record_mode;
  metadata["effective_parameters"]["recognition_only"] = !following;
  if (following)
    metadata["unavailable"] = {{"device_clock_alignment","unverified"},
      {"nees","no_ground_truth"},{"firmware_execution_ack","not_in_protocol"}};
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
  if (following) {
    json extra={{"run_id",run_id}};
    std::string state="normal";
    try { extra.update(run_following(frozen_config.string(),exiter,recorder,run_id,run_start,max_frames)); }
    catch (const std::exception & e) { state="exception"; extra["failure"]=e.what(); tools::logger()->error("Following run: {}",e.what()); }
    extra["duration_s"]=duration<double>(steady_clock::now()-run_start).count();
    const auto result=recorder.finish(state,extra);
    const auto report_command="python3 tools/analyze_recognition.py "+shell_quote(directory.string())+" --window=10";
    const int report_status=std::system(report_command.c_str());
    const auto feedback_command="python3 tools/plot_feedback.py --from-run "+shell_quote(directory.string())+
      " --output="+shell_quote((directory/"feedback").string());
    const int feedback_status=std::system(feedback_command.c_str());
    write_json(directory/"analysis_status.json",{{"report_success",report_status==0},
      {"feedback_report_success",feedback_status==0}});
    return state=="normal" && result.value("errors",0)==0 && report_status==0 && feedback_status==0 ? 0 : 1;
  }
  std::unique_ptr<io::Camera> camera;
  uint64_t processed = 0, read_timeouts = 0;
  std::string finish_state = "normal", failure;
  json camera_stats = nullptr;
  json source_description = nullptr;
  std::string stop_reason = "frame_limit_or_user_stop";
  steady_clock::time_point processing_start;
  double processing_duration = 0;
  rusage processing_usage_begin{};
  try {
    auto_aim::YOLO detector(frozen_config.string(), false);
    detector.set_diagnostics(record_mode != "off");
    tools::Plotter plotter("127.0.0.1",9870,"influx","recognition");
    cv::VideoCapture source;
    double source_fps = 0;
    double source_frame_count = 0;
    if (!video_path.empty()) {
      if (!source.open(video_path)) throw std::runtime_error("Cannot open video source");
      source_fps = source.get(cv::CAP_PROP_FPS);
      source_frame_count = source.get(cv::CAP_PROP_FRAME_COUNT);
      source_description = {{"fps",source_fps > 0 ? json(source_fps) : json(nullptr)},
        {"reported_frames",source_frame_count > 0 ? json(source_frame_count) : json(nullptr)},
        {"reported_metadata_verified",false}};
    } else camera = std::make_unique<io::Camera>(frozen_config.string());
    processing_start = steady_clock::now();
    getrusage(RUSAGE_SELF,&processing_usage_begin);
    json previous_settings;
    const double max_fps = yaml["recognition_max_fps"].as<double>(0);
    if (!std::isfinite(max_fps) || max_fps < 0) throw std::invalid_argument("Invalid recognition_max_fps");
    auto next_frame = steady_clock::now();
    while (!exiter.exit() && (max_frames == 0 || processed < static_cast<uint64_t>(max_frames))) {
      if (max_fps > 0) {
        std::this_thread::sleep_until(next_frame);
        next_frame = std::max(next_frame,steady_clock::now()) +
          duration_cast<steady_clock::duration>(duration<double>(1.0/max_fps));
      }
      const auto wait_start = steady_clock::now();
      cv::Mat image; steady_clock::time_point received; json camera_frame = nullptr;
      if (camera) {
        if (!camera->read_for(image,received,camera_frame,100ms)) { ++read_timeouts; continue; }
      } else {
        if (!source.read(image) || image.empty()) {
          stop_reason = "eof_or_decode_failure_unconfirmed";
          if (source_frame_count > 0 && processed < static_cast<uint64_t>(source_frame_count))
            throw std::runtime_error("Video decode ended before reported frame count");
          if (source_frame_count > 0) stop_reason = "reported_video_end";
          break;
        }
        received = steady_clock::now();
      }
      const auto detect_start = steady_clock::now();
      const auto armors = detector.detect(image,static_cast<int>(processed));
      const auto detect_end = steady_clock::now();
      json frame = {{"type","frame"}, {"run_id",run_id}, {"frame_id",processed},
        {"time_s",duration<double>(received-run_start).count()},
        {"timestamps",{{"host_receive_ns",monotonic_ns(received)},
          {"detect_start_ns",monotonic_ns(detect_start)}, {"detect_end_ns",monotonic_ns(detect_end)},
          {"camera_device_raw", camera_frame.is_object() ? camera_frame.value("device_timestamp_raw",json(nullptr)) : json(nullptr)},
          {"capture_time_ns",nullptr}}},
        {"camera",camera_frame}, {"detections",json::array()}, {"detector",detector.diagnostics()},
        {"pnp",nullptr}, {"tracker",nullptr}, {"imu",nullptr}, {"control",nullptr},
        {"source_video_frame",camera ? json(nullptr) : json(processed)},
        {"source_video_time_s",!camera && source_fps>0 ? json(processed/source_fps) : json(nullptr)},
        {"timings_ms",{{"camera_wait",duration<double,std::milli>(detect_start-wait_start).count()},
          {"detect",duration<double,std::milli>(detect_end-detect_start).count()},
          {"image_age",duration<double,std::milli>(detect_end-received).count()}}}};
      if (camera_frame.is_object()) {
        auto settings = camera_frame.at("actual_settings");
        settings.erase("readback_host_steady_ns");
        if (!previous_settings.is_null() && settings != previous_settings)
          frame["parameter_change"] = {{"steady_ns",monotonic_ns(received)},
            {"kind","camera_readback_observed_change"}, {"old",previous_settings},{"new",settings}};
        previous_settings = settings;
        if (processed == 0) {
          metadata["camera_actual_settings_at_first_frame"] = camera_frame.at("actual_settings");
          write_json(directory/"run.json",metadata);
        }
      }
      for (const auto & armor : armors) {
        json points = json::array();
        for (auto p : armor.points) points.push_back({p.x,p.y});
        cv::Rect box = cv::boundingRect(armor.points);
        frame["detections"].push_back({{"name",auto_aim::ARMOR_NAMES.at(armor.name)},
          {"color",auto_aim::COLORS.at(armor.color)}, {"type",auto_aim::ARMOR_TYPES.at(armor.type)},
          {"yolo_score",armor.confidence}, {"corner_scores",nullptr}, {"corners_xy",points},
          {"bbox_xywh",{box.x,box.y,box.width,box.height}},
          {"bbox_definition","axis_aligned_bounds_of_final_corners"}});
      }
      recorder.record_frame(image, frame);
      if (session_recorder.recording_enabled()) {
        // 与 SessionRecorder 的 frames.csv 对齐：check_session 需要这两组字段
        frame["image"] = {{"width", image.cols}, {"height", image.rows},
                          {"channels", image.channels()}, {"encoding", "BGR8"},
                          {"is_raw", true}};
        frame["timestamps"]["capture_timestamp_ns"] = monotonic_ns(received);
        frame["timestamps"]["process_timestamp_ns"] = monotonic_ns(detect_end);
        tools::FrameMeta session_meta;
        session_meta.frame_id = processed;
        session_meta.capture_timestamp_ns = monotonic_ns(received);
        session_meta.process_timestamp_ns = monotonic_ns(detect_end);
        session_meta.width = image.cols;
        session_meta.height = image.rows;
        session_meta.detect_ok = !armors.empty();
        session_meta.armor_count = static_cast<int>(armors.size());
        session_meta.target_valid = false;
        session_meta.process_ms = duration<double, std::milli>(detect_end - wait_start).count();
        session_meta.source_kind = camera ? "camera" : "video";
        session_recorder.record_frame(image.clone(), session_meta, frame);
      }
      ++processed;
      if (processed % 10 == 0)
        plotter.plot({{"processed_frames",processed},{"armor_count",armors.size()},
          {"image_age_ms",duration<double,std::milli>(detect_end-received).count()}});
      if (!headless) {
        for (const auto & armor : armors) {
          tools::draw_points(image,armor.points,{0,255,0});
          tools::draw_text(image,fmt::format("{} {:.3f}",auto_aim::ARMOR_NAMES.at(armor.name),
            armor.confidence),armor.center,{0,255,0});
        }
        cv::Mat display; cv::resize(image,display,{},.5,.5);
        cv::imshow("recognition",display);
        if (cv::waitKey(1) == 'q') break;
      }
    }
  } catch (const std::exception & e) {
    finish_state = "exception"; failure = e.what();
    tools::logger()->error("Recognition run failed: {}",failure);
  }
  if (camera) camera_stats = camera->diagnostics();
  if (processing_start != steady_clock::time_point{})
    processing_duration = duration<double>(steady_clock::now()-processing_start).count();
  camera.reset();
  rusage usage{};
  getrusage(RUSAGE_SELF,&usage);
  json extra = {{"run_id",run_id},{"processed_frames",processed},
    {"camera_wait_timeouts",read_timeouts}, {"camera_stats",camera_stats},
    {"duration_s",duration<double>(steady_clock::now()-run_start).count()},
    {"processing_duration_s",processing_duration},
    {"processing_fps",processing_duration > 0 ? json(processed/processing_duration) : json(nullptr)},
    {"failure",failure.empty() ? json(nullptr) : json(failure)}, {"signal_or_user_stop",exiter.exit()}};
  extra["source_video"] = source_description;
  extra["stop_reason"] = stop_reason;
  extra["resources"] = {{"max_rss_kib",usage.ru_maxrss},
    {"process_user_cpu_s",usage.ru_utime.tv_sec + usage.ru_utime.tv_usec/1e6},
    {"process_system_cpu_s",usage.ru_stime.tv_sec + usage.ru_stime.tv_usec/1e6}};
  extra["resources"]["processing_cpu_s"] =
    usage.ru_utime.tv_sec - processing_usage_begin.ru_utime.tv_sec +
    (usage.ru_utime.tv_usec - processing_usage_begin.ru_utime.tv_usec)/1e6 +
    usage.ru_stime.tv_sec - processing_usage_begin.ru_stime.tv_sec +
    (usage.ru_stime.tv_usec - processing_usage_begin.ru_stime.tv_usec)/1e6;
  const auto recording_status = recorder.finish(finish_state,extra);

  // 结束工作台 Session 并导出 AutoTuning zip（复用 debug 线工具链）
  json session_result = session_recorder.finish(finish_state, extra);
  tools::logger()->info("Session {} finished: {}", session_recorder.session_id(),
                        session_result.dump());
  int package_rc = -1;
  if (session_recorder.recording_enabled()) {
    const std::string session_dir = session_recorder.directory();
    const std::string check_cmd = "python3 tools/check_session.py " + shell_quote(session_dir);
    const int check_rc = std::system(check_cmd.c_str());
    const std::string cal_path = yaml["pnp_calibration"].as<std::string>(config_path);
    const std::string package_cmd = "python3 tools/session_to_package.py --session " +
                                    shell_quote(session_dir) + " --cal " + shell_quote(cal_path) +
                                    " --out auto_runs";
    package_rc = std::system(package_cmd.c_str());
    tools::logger()->info("Workbench package export: check_rc={} package_rc={}", check_rc,
                          package_rc);
  }
  const auto command = "python3 tools/analyze_recognition.py " + shell_quote(directory.string()) + " --window=10";
  const auto analysis_result = std::system(command.c_str());
  write_json(directory/"analysis_status.json",{{"process_exit_status",analysis_result},
    {"report_success",analysis_result == 0}});
  if (analysis_result != 0) tools::logger()->error("Offline report failed; rerun: {}",command);
  tools::logger()->info("Recognition finished: {} processed frames; run {}",processed,run_id);
  return finish_state == "normal" && recording_status.value("errors",0) == 0 &&
    !recording_status.contains("status_write_error") && analysis_result == 0 ? 0 : 1;
}
}  // namespace


namespace
{
json run_following(const std::string & config_path, tools::Exiter & exiter,
                   tools::Recorder & recorder, const std::string & run_id,
                   steady_clock::time_point run_start, int max_frames)
{
  tools::Plotter plotter("127.0.0.1", 9870, "influx", "vision");

  io::CBoard cboard(config_path);
  io::Camera camera(config_path);

  auto_aim::multithread::MultiThreadDetector detector(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);
  auto_aim::multithread::CommandGener commandgener(shooter, aimer, cboard, plotter, true);

  detector.set_diagnostics(true);
  std::atomic<bool> capture_stop{false}, capture_failed{false};
  std::exception_ptr capture_error;
  uint64_t capture_id = 0, processed = 0;
  auto processing_start = steady_clock::now();
  auto detect_thread = std::thread([&]() {
    try {
      cv::Mat img; steady_clock::time_point t; json camera_metadata;
      while (!exiter.exit() && !capture_stop) {
        if (!camera.read_for(img,t,camera_metadata,100ms)) continue;
        detector.push_frame(img,t,capture_id++,camera_metadata);
      }
    } catch (...) { capture_error=std::current_exception(); capture_failed=true; }
  });

  auto mode = io::Mode::idle;
  auto last_mode = io::Mode::idle;

  try {
  while (!exiter.exit() && (max_frames == 0 || processed < static_cast<uint64_t>(max_frames))) {
    auto t0 = std::chrono::steady_clock::now();
    /// 自瞄核心逻辑
    auto_aim::multithread::MultiThreadDetector::DebugFrame captured;
    if (!detector.read_frame(captured,100ms)) {
      if (capture_failed) std::rethrow_exception(capture_error);
      continue;
    }
    auto img = captured.image.clone();
    auto armors = captured.armors;
    const auto detected_armors = armors;
    const auto t = captured.timestamp;
    Eigen::Quaterniond q = cboard.imu_at(t - 1ms);
    mode = cboard.mode.load();

    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", io::MODES[mode]);
      last_mode = mode;
    }

    solver.set_R_gimbal2world(q);

    Eigen::Vector3d ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    auto targets = tracker.track(armors, t);

    commandgener.push(targets, t, cboard.bullet_speed, ypr);  // 发送给决策线程

    /// debug
    tools::draw_text(img, fmt::format("[{}]", tracker.state()), {10, 30}, {255, 255, 255});

    nlohmann::json data;
    data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

    // 装甲板原始观测数据
    data["armor_num"] = armors.size();
    data["debug"]["detected_armor_count"] = armors.size();
    data["debug"]["target_valid"] = !targets.empty();
    data["debug"]["prediction_displayed"] = false;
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
      solver.solve(*armor);
      data["armor_x"] = armor->xyz_in_world[0];
      data["armor_y"] = armor->xyz_in_world[1];
      data["armor_yaw"] = armor->ypr_in_world[0] * 57.3;
      data["armor_yaw_raw"] = armor->yaw_raw * 57.3;
    }

    // Tracker 只保留敌方检测；青色为本帧原图坐标中的检测四角点。
    for (const auto & armor : armors) tools::draw_points(img, armor.points, {255, 255, 0});

    auto snapshot = commandgener.latest_debug();
    if (snapshot) {
      data["debug"]["result_age_s"] =
        tools::delta_time(std::chrono::steady_clock::now(), snapshot->generated_time);
      data["debug"]["result_frame_gap_s"] = tools::delta_time(t, snapshot->aim.image_time);
      data["debug"]["aim_status"] = snapshot->aim.status;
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
          auto image_points = solver.reproject_armor(
            aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
          tools::draw_points(img, image_points, {0, 0, 255});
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
    }

    // 云台响应情况
    data["gimbal_yaw"] = ypr[0] * 57.3;
    data["gimbal_pitch"] = ypr[1] * 57.3;
    data["bullet_speed"] = cboard.bullet_speed.load();

    tools::draw_text(img, "cyan: detected  green: current model (all plates)  red: future aim", {10, 60}, {255, 255, 255});

    json logged = {{"type","frame"},{"run_id",run_id},{"frame_id",captured.frame_id},
      {"time_s",duration<double>(t-run_start).count()},
      {"timestamps",{{"host_receive_ns",monotonic_ns(t)},{"capture_time_ns",nullptr}}},
      {"camera",captured.camera_metadata},{"detector",captured.detector_diagnostics},
      {"detections",json::array()},{"timings_ms",{{"pipeline",duration<double,std::milli>(steady_clock::now()-t0).count()},
        {"image_age",duration<double,std::milli>(steady_clock::now()-t).count()}}},
      {"tracker",data},{"communication",cboard.status()},
      {"communication_snapshot_observed_host_ns",monotonic_ns()},
      {"imu",{{"used_quaternion_wxyz",{q.w(),q.x(),q.y(),q.z()}},
        {"requested_host_steady_ns",monotonic_ns(t-1ms)},
        {"clock_alignment","host_receipt_interpolation_not_verified_exposure_alignment"}}}};
    for (const auto & armor : detected_armors) {
      json corners=json::array();
      for (auto point : armor.points) corners.push_back({point.x,point.y});
      const auto box=cv::boundingRect(armor.points);
      logged["detections"].push_back({{"name",auto_aim::ARMOR_NAMES.at(armor.name)},
        {"color",auto_aim::COLORS.at(armor.color)},{"type",auto_aim::ARMOR_TYPES.at(armor.type)},
        {"yolo_score",armor.confidence},{"corner_scores",nullptr},{"corners_xy",corners},
        {"bbox_xywh",{box.x,box.y,box.width,box.height}}});
    }
    if (snapshot) {
      logged["command_snapshot"]={{"generated_host_steady_ns",monotonic_ns(snapshot->generated_time)},
        {"image_host_steady_ns",monotonic_ns(snapshot->aim.image_time)},
        {"has_target",snapshot->has_target},{"control",snapshot->command.control},
        {"shoot",snapshot->command.shoot},{"yaw_rad",snapshot->command.yaw},
        {"pitch_rad",snapshot->command.pitch}};
    } else logged["command_snapshot"]=nullptr;
    recorder.record_frame(captured.image,std::move(logged));
    ++processed;

    plotter.plot(data);

    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(1);
    if (key == 'q') break;
  }

  }
  catch (...) {
    capture_stop=true;
    if (detect_thread.joinable()) detect_thread.join();
    throw;
  }
  capture_stop=true;
  if (detect_thread.joinable()) detect_thread.join();
  return {{"processed_frames",processed},{"camera_stats",camera.diagnostics()},
    {"detector_stats",detector.diagnostics()},
    {"processing_duration_s",duration<double>(steady_clock::now()-processing_start).count()},
    {"processing_fps",processed/std::max(1e-9,duration<double>(steady_clock::now()-processing_start).count())},
    {"shooting_enabled",YAML::LoadFile(config_path)["auto_fire"].as<bool>()},
    {"window","reprojection"}};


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
