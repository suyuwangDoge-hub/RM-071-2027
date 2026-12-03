#include <fmt/core.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numeric>
#include <optional>
#include <string>
#include <vector>
#include <sys/resource.h>
#include <unistd.h>
#include <Eigen/Geometry>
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

constexpr int kSchemaVersion = 1;

std::string read_text(const fs::path & path)
{
  std::ifstream input(path, std::ios::binary);
  if (!input) throw std::runtime_error("Cannot read " + path.string());
  return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

std::string shell_quote(const std::string & text)
{
  std::string result = "'";
  for (char c : text) result += c == '\'' ? "'\\''" : std::string(1, c);
  return result + "'";
}

std::string command_output(const std::string & command)
{
  std::string output;
  std::array<char, 4096> buffer{};
  auto * pipe = popen((command + " 2>/dev/null").c_str(), "r");
  if (!pipe) return {};
  while (fgets(buffer.data(), buffer.size(), pipe)) output += buffer.data();
  if (pclose(pipe) != 0) return {};
  while (!output.empty() && (output.back() == '\n' || output.back() == '\r')) output.pop_back();
  return output;
}

json hash_file(const fs::path & path)
{
  const auto output = command_output("sha256sum -- " + shell_quote(path.string()));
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
  const auto value = node.as<std::string>();
  auto parsed = json::parse(value, nullptr, false);
  return parsed.is_discarded() ? json(value) : parsed;
}

int64_t monotonic_ns(steady_clock::time_point t = steady_clock::now())
{
  return duration_cast<nanoseconds>(t.time_since_epoch()).count();
}

json number_or_null(double value) { return std::isfinite(value) ? json(value) : json(nullptr); }

json vector_json(const Eigen::Vector3d & value)
{
  return json::array({number_or_null(value[0]), number_or_null(value[1]),
                      number_or_null(value[2])});
}

json vector_json(const Eigen::Vector4d & value)
{
  return json::array({number_or_null(value[0]), number_or_null(value[1]),
                      number_or_null(value[2]), number_or_null(value[3])});
}

json matrix_diagonal_json(const Eigen::MatrixXd & matrix)
{
  json result = json::array();
  for (int i = 0; i < matrix.rows() && i < matrix.cols(); ++i)
    result.push_back(number_or_null(matrix(i, i)));
  return result;
}

json points_json(const std::vector<cv::Point2f> & points)
{
  json result = json::array();
  for (const auto & point : points)
    result.push_back({number_or_null(point.x), number_or_null(point.y)});
  return result;
}

json latency_stats(std::vector<double> values)
{
  if (values.empty()) return nullptr;
  std::sort(values.begin(), values.end());
  auto quantile = [&](double q) {
    const double position = (values.size() - 1) * q;
    const auto lower = static_cast<std::size_t>(std::floor(position));
    const auto upper = static_cast<std::size_t>(std::ceil(position));
    return values[lower] + (values[upper] - values[lower]) * (position - lower);
  };
  const double sum = std::accumulate(values.begin(), values.end(), 0.0);
  return {{"count", values.size()},
          {"mean", sum / values.size()},
          {"p50", quantile(0.50)},
          {"p95", quantile(0.95)},
          {"p99", quantile(0.99)},
          {"min", values.front()},
          {"max", values.back()}};
}

json detection_json(const auto_aim::Armor & armor, std::size_t index)
{
  const auto box = cv::boundingRect(armor.points);
  return {{"detection_id", index},
          {"class_id", nullptr},
          {"class_id_note", "current YOLOv5 Armor constructor does not populate class_id"},
          {"name", auto_aim::ARMOR_NAMES.at(armor.name)},
          {"color", auto_aim::COLORS.at(armor.color)},
          {"type", auto_aim::ARMOR_TYPES.at(armor.type)},
          {"yolo_score", number_or_null(armor.confidence)},
          {"corner_scores", nullptr},
          {"corners_xy", points_json(armor.points)},
          {"bbox_xywh", {box.x, box.y, box.width, box.height}},
          {"bbox_definition", "axis_aligned_bounds_of_final_corners"},
          {"corner_score_available", false},
          {"ratio", number_or_null(armor.ratio)},
          {"rectangular_error", number_or_null(armor.rectangular_error)}};
}

json detections_json(const std::list<auto_aim::Armor> & armors)
{
  json result = json::array();
  std::size_t index = 0;
  for (const auto & armor : armors) result.push_back(detection_json(armor, index++));
  return result;
}

json coordinate_frames()
{
  return {{"camera",
           "OpenCV right-handed camera frame: +x right, +y down, +z forward; unit m"},
          {"gimbal",
           "right-handed gimbal frame; origin is the calibrated gimbal origin; unit m"},
          {"world",
           "right-handed world frame from IMU yaw; +z up; origin follows the IMU/odometry "
           "definition used by Solver; unit m"},
          {"angles", "radians unless a field name ends with _deg"},
          {"quaternion", "w,x,y,z; normalized"}};
}

json build_run_metadata(
  const std::string & config_source, const std::string & effective_config, int argc, char ** argv,
  bool following, const std::string & video_path, bool headless, int max_frames,
  const YAML::Node & yaml)
{
  json metadata = {
    {"entry", "mt_auto_aim_debug"},
    {"pipeline", following ? "existing_multithread_follow_observed" : "recognition_only_synchronous_yolo"},
    {"source_kind", video_path.empty() ? "camera" : "video"},
    {"clock_note",
     "All timestamps are host steady_clock nanoseconds. session_info.json pairs a wall-clock "
     "anchor with the steady anchor; camera exposure and device clocks are not aligned."},
    {"config_source", fs::absolute(config_source).string()},
    {"config_effective", fs::absolute(effective_config).string()},
    {"config_sha256", hash_file(effective_config)},
    {"cwd", fs::current_path().string()},
    {"command", json::array()},
    {"environment", command_output("uname -a")},
    {"opencv_version", CV_VERSION},
    {"git_commit", nullptr},
    {"git_status", nullptr},
    {"binary_sha256", hash_file("/proc/" + std::to_string(getpid()) + "/exe")},
    {"effective_overrides",
     {{"headless", headless}, {"max_frames", max_frames}, {"recognition_only", !following},
      {"video_source", video_path.empty() ? json(nullptr) : json(video_path)}}},
    {"models", json::object()},
    {"unavailable",
     following
       ? json{{"nees", "no_ground_truth"},
              {"device_clock_alignment", "unverified"},
              {"firmware_execution_ack", "not_in_protocol"},
              {"can_raw_frames", "not_recorded_in_this_version"}}
       : json{{"pnp", "recognition_only"}, {"tracker", "recognition_only"},
              {"imu", "recognition_only"}, {"control", "recognition_only"},
              {"nees", "no_ground_truth"}}}};
  for (int i = 0; i < argc; ++i) metadata["command"].push_back(argv[i]);

  const auto model_keys = {"yolov5_model_path", "yolov8_model_path", "yolo11_model_path",
                           "classify_model"};
  for (const auto * key : model_keys) {
    const auto path = yaml[key].as<std::string>("");
    if (!path.empty() && fs::exists(path)) metadata["models"][path] = hash_file(path);
  }
  const auto commit = command_output("git rev-parse HEAD");
  if (!commit.empty()) {
    metadata["git_commit"] = commit;
    metadata["git_status"] = command_output("git status --porcelain");
  }
  return metadata;
}

json base_timestamps(
  const std::string & session_id, const cv::Mat & image, int64_t capture_ns, int64_t process_ns,
  const json & camera_metadata)
{
  json timestamps = {
    {"capture_timestamp_ns", capture_ns},
    {"process_timestamp_ns", process_ns},
    {"capture_time_source", "host_steady_after_camera_receipt"},
    {"process_time_source", "host_steady_after_vision_processing"},
    {"clock", "std::chrono::steady_clock"},
    {"unit", "ns"},
    {"camera_device_timestamp_raw",
     camera_metadata.is_object() ? camera_metadata.value("device_timestamp_raw", json(nullptr))
                                 : json(nullptr)},
    {"camera_device_timestamp_unit",
     camera_metadata.is_object() ? camera_metadata.value("device_timestamp_unit", json(nullptr))
                                 : json(nullptr)},
    {"sdk_host_timestamp_raw",
     camera_metadata.is_object() ? camera_metadata.value("sdk_host_timestamp_raw", json(nullptr))
                                 : json(nullptr)}};
  (void)session_id;
  (void)image;
  return timestamps;
}

json build_imu(
  const Eigen::Quaterniond & q, const Eigen::Vector3d & gimbal_ypr,
  steady_clock::time_point image_time, steady_clock::time_point request_time, io::CBoard & cboard)
{
  const auto quaternion_norm = q.norm();
  const auto speed = cboard.bullet_speed.load();
  return {
    {"quaternion_wxyz", {number_or_null(q.w()), number_or_null(q.x()), number_or_null(q.y()),
                         number_or_null(q.z())}},
    {"quaternion_norm", number_or_null(quaternion_norm)},
    {"quaternion_time_ns", monotonic_ns(request_time)},
    {"image_timestamp_ns", monotonic_ns(image_time)},
    {"quaternion_minus_image_ns", monotonic_ns(request_time) - monotonic_ns(image_time)},
    {"raw_can_sample_time_ns", nullptr},
    {"raw_can_sample_time_source", "not_exposed_by_current_CBoard_imu_at"},
    {"quaternion_time_source",
     "CBoard::imu_at(image_time - 1ms): the value is interpolated to this requested host "
     "steady timestamp; raw CAN sample timestamps are not exposed by the current interface"},
    {"gimbal_yaw_rad", number_or_null(gimbal_ypr[0])},
    {"gimbal_pitch_rad", number_or_null(gimbal_ypr[1])},
    {"gimbal_roll_rad", number_or_null(gimbal_ypr[2])},
    {"feedback_valid", cboard.feedback_valid()},
    {"valid", cboard.feedback_valid() && std::isfinite(quaternion_norm) &&
                std::abs(quaternion_norm - 1.0) < 1e-3},
    {"bullet_speed_mps", number_or_null(speed)},
    {"bullet_speed_valid", cboard.feedback_valid() && speed > 0},
    {"mode", io::MODES.at(static_cast<std::size_t>(cboard.mode.load()))},
    {"shoot_mode", io::SHOOT_MODES.at(static_cast<std::size_t>(cboard.shoot_mode.load()))},
    {"ft_angle_rad", number_or_null(cboard.ft_angle.load())}};
}

json build_command_snapshot(const std::optional<auto_aim::multithread::CommandGener::DebugSnapshot> & snapshot)
{
  if (!snapshot) return nullptr;
  return {{"generated_host_steady_ns", monotonic_ns(snapshot->generated_time)},
          {"image_host_steady_ns", monotonic_ns(snapshot->aim.image_time)},
          {"prediction_host_steady_ns", monotonic_ns(snapshot->aim.prediction_time)},
          {"has_target", snapshot->has_target},
          {"control", snapshot->command.control},
          {"shoot", snapshot->command.shoot},
          {"yaw_rad", number_or_null(snapshot->command.yaw)},
          {"pitch_rad", number_or_null(snapshot->command.pitch)},
          {"aim_status", snapshot->aim.status},
          {"point_valid", snapshot->point.valid},
          {"aim_xyza_in_world", vector_json(snapshot->point.xyza)},
          {"target_name", auto_aim::ARMOR_NAMES.at(snapshot->target_name)}};
}

json run_following(
  const std::string & config_path, tools::Exiter & exiter, tools::SessionRecorder & recorder,
  const std::string & session_id, steady_clock::time_point run_start, int max_frames)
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

  detector.set_diagnostics(recorder.recording_enabled());
  std::atomic<bool> capture_stop{false}, capture_failed{false};
  std::exception_ptr capture_error;
  uint64_t capture_id = 0, processed = 0;
  std::vector<double> processing_ms;
  processing_ms.reserve(4096);
  const auto processing_start = steady_clock::now();
  std::thread detect_thread = std::thread([&]() {
    try {
      cv::Mat img;
      steady_clock::time_point t;
      json camera_metadata;
      while (!exiter.exit() && !capture_stop) {
        if (!camera.read_for(img, t, camera_metadata, 100ms)) continue;
        detector.push_frame(img, t, capture_id++, camera_metadata);
      }
    } catch (...) {
      capture_error = std::current_exception();
      capture_failed = true;
    }
  });

  auto mode = io::Mode::idle;
  auto last_mode = io::Mode::idle;

  try {
    while (!exiter.exit() && (max_frames == 0 || processed < static_cast<uint64_t>(max_frames))) {
      const auto loop_start = steady_clock::now();
      auto_aim::multithread::MultiThreadDetector::DebugFrame captured;
      if (!detector.read_frame(captured, 100ms)) {
        if (capture_failed) std::rethrow_exception(capture_error);
        continue;
      }

      // The image is owned by this thread after read_frame(); clone only for the
      // existing debug drawings, then move the untouched pixels to the recorder.
      cv::Mat raw_image = std::move(captured.image);
      cv::Mat img = raw_image.clone();
      auto armors = captured.armors;
      const auto detected_armors = armors;
      const auto t = captured.timestamp;
      const auto imu_request = t - 1ms;
      Eigen::Quaterniond q = cboard.imu_at(imu_request);
      mode = cboard.mode.load();

      if (last_mode != mode) {
        tools::logger()->info("Switch to {}", io::MODES[mode]);
        last_mode = mode;
      }

      solver.set_R_gimbal2world(q);
      const Eigen::Vector3d ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

      auto targets = tracker.track(armors, t);
      commandgener.push(targets, t, cboard.bullet_speed, ypr);

      /// debug
      tools::draw_text(img, fmt::format("[{}]", tracker.state()), {10, 30}, {255, 255, 255});

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), loop_start);
      data["armor_num"] = armors.size();
      data["debug"]["detected_armor_count"] = armors.size();
      data["debug"]["target_valid"] = !targets.empty();
      data["debug"]["prediction_displayed"] = false;
      data["debug"]["image_age_s"] = tools::delta_time(std::chrono::steady_clock::now(), t);

      auto_aim::Armor * debug_armor = nullptr;
      bool debug_yaw_raw_available = false;
      if (!armors.empty()) {
        auto min_x = 1e10;
        auto * armor = &armors.front();
        for (auto & candidate : armors) {
          if (candidate.center.x < min_x) {
            min_x = candidate.center.x;
            armor = &candidate;
          }
        }
        debug_armor = armor;
        solver.solve(*debug_armor);
        data["armor_x"] = debug_armor->xyz_in_world[0];
        data["armor_y"] = debug_armor->xyz_in_world[1];
        data["armor_yaw"] = debug_armor->ypr_in_world[0] * 57.3;
        const bool balance =
          debug_armor->type == auto_aim::ArmorType::big &&
          (debug_armor->name == auto_aim::ArmorName::three ||
           debug_armor->name == auto_aim::ArmorName::four ||
           debug_armor->name == auto_aim::ArmorName::five);
        if (balance) {
          // Solver intentionally returns before optimize_yaw for balance armor,
          // so yaw_raw is not populated for this frame.
          data["armor_yaw_raw"] = nullptr;
        } else {
          data["armor_yaw_raw"] = debug_armor->yaw_raw * 57.3;
          debug_yaw_raw_available = true;
        }
      }

      // Tracker 只保留敌方检测；青色为本帧原图坐标中的检测四角点。
      for (const auto & armor : armors) tools::draw_points(img, armor.points, {255, 255, 0});

      const auto snapshot = commandgener.latest_debug();
      if (snapshot) {
        data["debug"]["result_age_s"] =
          tools::delta_time(std::chrono::steady_clock::now(), snapshot->generated_time);
        data["debug"]["result_frame_gap_s"] = tools::delta_time(t, snapshot->aim.image_time);
        data["debug"]["aim_status"] = snapshot->aim.status;
      }

      std::vector<std::vector<cv::Point2f>> model_corners;
      json model_reprojections = json::array();
      if (!targets.empty()) {
        auto target = targets.front();
        const auto armor_xyza_list = target.armor_xyza_list();
        model_corners.reserve(armor_xyza_list.size());
        for (std::size_t i = 0; i < armor_xyza_list.size(); ++i) {
          const Eigen::Vector4d & xyza = armor_xyza_list[i];
          auto image_points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          tools::draw_points(img, image_points, {0, 255, 0});
          model_corners.push_back(image_points);
          model_reprojections.push_back(
            {{"model_armor_id", i}, {"xyza_in_world", vector_json(xyza)},
             {"corners_xy", points_json(image_points)}});
        }

        // 命令线程的瞄点属于未来时刻；只显示与本帧及本目标接近的完整快照。
        if (snapshot) {
          const double frame_gap = tools::delta_time(t, snapshot->aim.image_time);
          const double result_age =
            tools::delta_time(std::chrono::steady_clock::now(), snapshot->generated_time);
          const bool show_prediction = snapshot->has_target && snapshot->point.valid &&
                                       snapshot->target_name == target.name &&
                                       std::abs(frame_gap) < 0.05 && result_age < 0.1;
          data["debug"]["prediction_displayed"] = show_prediction;
          if (show_prediction) {
            const auto & aim_xyza = snapshot->point.xyza;
            auto image_points =
              solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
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

      tools::draw_text(
        img, "cyan: detected  green: current model (all plates)  red: future aim", {10, 60},
        {255, 255, 255});

      const auto process_end = steady_clock::now();
      const auto loop_ms = duration<double, std::milli>(process_end - loop_start).count();
      processing_ms.push_back(loop_ms);

      const json detections = detections_json(detected_armors);
      json pnp = nullptr;
      if (debug_armor != nullptr) {
        std::int64_t debug_detection_id = -1;
        for (std::size_t i = 0; i < detected_armors.size(); ++i) {
          const auto & candidate = *std::next(detected_armors.begin(), i);
          if (cv::norm(candidate.center - debug_armor->center) < 1e-6) {
            debug_detection_id = static_cast<std::int64_t>(i);
            break;
          }
        }
        const auto camera_xyz = solver.world2camera(debug_armor->xyz_in_world);
        const auto reprojected = solver.reproject_armor(
          debug_armor->xyz_in_world, debug_armor->ypr_in_world[0], debug_armor->type,
          debug_armor->name);
        double reprojection_error = 0;
        for (std::size_t i = 0; i < reprojected.size() && i < debug_armor->points.size(); ++i)
          reprojection_error += cv::norm(reprojected[i] - debug_armor->points[i]);
        if (!reprojected.empty()) reprojection_error /= reprojected.size();
        pnp = {
          {"coordinate_frames", coordinate_frames()},
          {"detection",
           {{"detection_id", debug_detection_id},
            {"name", auto_aim::ARMOR_NAMES.at(debug_armor->name)},
            {"color", auto_aim::COLORS.at(debug_armor->color)},
            {"type", auto_aim::ARMOR_TYPES.at(debug_armor->type)},
            {"xyz_in_camera_m", vector_json(camera_xyz)},
            {"xyz_in_gimbal_m", vector_json(debug_armor->xyz_in_gimbal)},
            {"xyz_in_world_m", vector_json(debug_armor->xyz_in_world)},
            {"ypr_in_gimbal_rad", vector_json(debug_armor->ypr_in_gimbal)},
            {"ypr_in_world_rad", vector_json(debug_armor->ypr_in_world)},
            {"yaw_raw_rad",
             debug_yaw_raw_available ? number_or_null(debug_armor->yaw_raw) : json(nullptr)},
            {"ypd_in_world_rad_rad_m", vector_json(debug_armor->ypd_in_world)},
            {"reprojected_corners_xy", points_json(reprojected)},
            {"reprojection_error_px_mean", number_or_null(reprojection_error)},
            {"source", "existing debug solve of the leftmost detected armor"}}},
          {"target", nullptr}};
      }

      json tracker_payload = data;
      tracker_payload["state"] = tracker.state();
      tracker_payload["target_valid"] = !targets.empty();
      tracker_payload["target_count"] = targets.size();
      tracker_payload["frame_id"] = captured.frame_id;
      if (!targets.empty()) {
        const auto & target = targets.front();
        const auto x = target.ekf_x();
        const Eigen::Vector3d center_world{x[0], x[2], x[4]};
        const auto center_camera = solver.world2camera(center_world);

        double best_error = 1e10;
        std::int64_t best_detection = -1;
        std::int64_t best_model = -1;
        for (std::size_t detection_index = 0; detection_index < detected_armors.size();
             ++detection_index) {
          const auto & detection = *std::next(detected_armors.begin(), detection_index);
          for (std::size_t model_index = 0; model_index < model_corners.size(); ++model_index) {
            const auto & projected = model_corners[model_index];
            if (projected.size() != detection.points.size() || projected.empty()) continue;
            double error = 0;
            for (std::size_t point = 0; point < projected.size(); ++point)
              error += cv::norm(projected[point] - detection.points[point]);
            error /= projected.size();
            if (error < best_error) {
              best_error = error;
              best_detection = static_cast<std::int64_t>(detection_index);
              best_model = static_cast<std::int64_t>(model_index);
            }
          }
        }

        tracker_payload["target"] = {
          {"name", auto_aim::ARMOR_NAMES.at(target.name)},
          {"type", auto_aim::ARMOR_TYPES.at(target.armor_type)},
          {"last_id", target.last_id},
          {"jumped", target.jumped},
          {"isinit", target.isinit},
          {"state_timestamp_ns", monotonic_ns(target.timestamp())},
          {"state_age_ms",
           number_or_null(tools::delta_time(std::chrono::steady_clock::now(), target.timestamp()) *
                          1000.0)},
          {"center_xyz_in_world_m", vector_json(center_world)},
          {"center_xyz_in_camera_m", vector_json(center_camera)},
          {"center_velocity_world_mps",
           {number_or_null(x[1]), number_or_null(x[3]), number_or_null(x[5])}},
          {"yaw_rad", number_or_null(x[6])},
          {"yaw_rate_rad_s", number_or_null(x[7])},
          {"radius_m", number_or_null(x[8])},
          {"alternating_radius_delta_m", number_or_null(x[9])},
          {"height_delta_m", number_or_null(x[10])},
          {"model_armors", model_reprojections},
          {"reprojection_error_px_mean", best_error < 1e9 ? json(best_error) : json(nullptr)},
          {"reprojection_error_association",
           "nearest model-corner set to a detected armor; not the tracker's internal match"},
          {"reprojection_detection_id", best_detection >= 0 ? json(best_detection) : json(nullptr)},
          {"reprojection_model_armor_id", best_model >= 0 ? json(best_model) : json(nullptr)}};

        json ekf_x_values = json::array();
        for (int i = 0; i < x.size(); ++i) ekf_x_values.push_back(number_or_null(x[i]));
        tracker_payload["ekf"] = {
          {"state_order", {"x", "vx", "y", "vy", "z", "vz", "a", "w", "r", "l", "h"}},
          {"x", ekf_x_values},
          {"P_diag", matrix_diagonal_json(target.ekf().P)},
          {"residual_yaw", number_or_null(target.ekf().data.at("residual_yaw"))},
          {"residual_pitch", number_or_null(target.ekf().data.at("residual_pitch"))},
          {"residual_distance", number_or_null(target.ekf().data.at("residual_distance"))},
          {"residual_angle", number_or_null(target.ekf().data.at("residual_angle"))},
          {"nis", number_or_null(target.ekf().data.at("nis"))},
          {"nis_fail", number_or_null(target.ekf().data.at("nis_fail"))},
          {"nees", number_or_null(target.ekf().data.at("nees"))},
          {"nees_fail", number_or_null(target.ekf().data.at("nees_fail"))},
          {"nees_note", "internal EKF consistency value, not ground-truth NEES"},
          {"recent_nis_failures", number_or_null(target.ekf().data.at("recent_nis_failures"))},
          {"recent_nis_window", target.ekf().window_size},
          {"covariance_note", "P is recorded as its 11-element diagonal; full P is not logged"}};

        if (pnp.is_null()) pnp = {{"coordinate_frames", coordinate_frames()},
                                  {"detection", nullptr},
                                  {"target", nullptr}};
        pnp["target"] = {{"name", auto_aim::ARMOR_NAMES.at(target.name)},
                         {"type", auto_aim::ARMOR_TYPES.at(target.armor_type)},
                         {"last_id", target.last_id},
                         {"center_xyz_in_world_m", vector_json(center_world)},
                         {"center_xyz_in_camera_m", vector_json(center_camera)},
                         {"center_velocity_world_mps",
                          {number_or_null(x[1]), number_or_null(x[3]), number_or_null(x[5])}},
                         {"yaw_rad", number_or_null(x[6])},
                         {"yaw_rate_rad_s", number_or_null(x[7])},
                         {"radius_m", number_or_null(x[8])},
                         {"alternating_radius_delta_m", number_or_null(x[9])},
                         {"height_delta_m", number_or_null(x[10])},
                         {"model_armors", model_reprojections},
                         {"reprojection_error_px_mean",
                          best_error < 1e9 ? json(best_error) : json(nullptr)},
                         {"reprojection_error_association",
                          "nearest model-corner set to a detected armor; not the tracker's "
                          "internal match"},
                         {"reprojection_detection_id",
                          best_detection >= 0 ? json(best_detection) : json(nullptr)},
                         {"reprojection_model_armor_id",
                          best_model >= 0 ? json(best_model) : json(nullptr)}};
      }

      const json imu = build_imu(q, ypr, t, imu_request, cboard);
      const json command_snapshot = build_command_snapshot(snapshot);

      tools::FrameMeta meta;
      meta.frame_id = captured.frame_id;
      meta.capture_timestamp_ns = monotonic_ns(t);
      meta.process_timestamp_ns = monotonic_ns(process_end);
      meta.width = raw_image.cols;
      meta.height = raw_image.rows;
      meta.detect_ok = !detected_armors.empty();
      meta.armor_count = static_cast<int>(detected_armors.size());
      meta.target_valid = !targets.empty();
      meta.process_ms = loop_ms;
      meta.source_kind = "camera";

      if (recorder.recording_enabled()) {
        json logged = nullptr;
        if (recorder.telemetry_enabled()) {
          logged = {
            {"schema_version", kSchemaVersion},
            {"type", "vision_frame"},
            {"session_id", session_id},
            {"frame_id", captured.frame_id},
            {"time_s", duration<double>(t - run_start).count()},
            {"timestamps", base_timestamps(session_id, raw_image, monotonic_ns(t),
                                           monotonic_ns(process_end), captured.camera_metadata)},
            {"source",
             {{"kind", "camera"},
              {"video_path", nullptr},
              {"source_video_frame", nullptr},
              {"source_video_time_s", nullptr}}},
            {"image",
             {{"width", raw_image.cols},
              {"height", raw_image.rows},
              {"channels", raw_image.channels()},
              {"encoding", "BGR8"},
              {"is_raw", true},
              {"note",
               "captured.image is the detector-owned raw frame; display drawings are on a clone"}}},
            {"camera", captured.camera_metadata},
            {"detector", captured.detector_diagnostics},
            {"detections", detections},
            {"detection",
             {{"armor_count", static_cast<int>(detected_armors.size())},
              {"detect_ok", !detected_armors.empty()}}},
            {"pnp", pnp},
            {"tracker", tracker_payload},
            {"imu", imu},
            {"control", {{"command_snapshot", command_snapshot}}},
            {"command_snapshot", command_snapshot},
            {"communication", cboard.status()},
            {"coordinate_frames", coordinate_frames()},
            {"timings_ms",
             {{"loop", loop_ms},
              {"pipeline", loop_ms},
              {"image_age", duration<double, std::milli>(process_end - t).count()},
              {"record_enqueue", nullptr}}},
            {"record_hint",
             {{"video_frame_index_filled_by_recorder", true},
              {"capture_timestamp_is_not_exposure_time", true}}}};
        }
        recorder.record_frame(std::move(raw_image), meta, std::move(logged));
      }
      ++processed;

      if (processed % 10 == 0)
        plotter.plot(
          {{"processed_frames", processed},
           {"armor_count", armors.size()},
           {"image_age_ms", duration<double, std::milli>(process_end - t).count()}});

      // Preserve the original following-entry display behavior: the
      // "reprojection" window is always used here.
      cv::resize(img, img, {}, 0.5, 0.5);
      cv::imshow("reprojection", img);
      if (cv::waitKey(1) == 'q') break;
    }
  } catch (...) {
    capture_stop = true;
    if (detect_thread.joinable()) detect_thread.join();
    throw;
  }
  capture_stop = true;
  if (detect_thread.joinable()) detect_thread.join();
  const auto processing_duration = duration<double>(steady_clock::now() - processing_start).count();
  tools::logger()->info("Processing latency_ms: {}", latency_stats(processing_ms).dump());
  return {{"processed_frames", processed},
          {"camera_stats", camera.diagnostics()},
          {"detector_stats", detector.diagnostics()},
          {"processing_duration_s", processing_duration},
          {"processing_fps", processed / std::max(1e-9, processing_duration)},
          {"processing_latency_ms", latency_stats(processing_ms)},
          {"shooting_enabled", YAML::LoadFile(config_path)["auto_fire"].as<bool>()},
          {"window", "reprojection"}};
}

int recognition_run(
  const std::string & config_path, cv::CommandLineParser & cli, int argc, char ** argv,
  tools::Exiter & exiter)
{
  auto yaml = YAML::LoadFile(config_path);
  const bool following =
    !cli.get<bool>("recognition-only") && !yaml["recognition_only"].as<bool>(false);
  const auto video_path = cli.get<std::string>("video");
  if (following && !video_path.empty())
    throw std::invalid_argument("Use --recognition-only=true for offline video replay");

  tools::SessionRecorder::Options options;
  try {
    options = tools::SessionRecorder::options_from_yaml(yaml);
  } catch (const std::exception & error) {
    tools::logger()->error("[recording] invalid session_recording configuration: {}", error.what());
    options.enabled = false;
  }
  const auto record_mode = cli.get<std::string>("record-mode");
  if (!record_mode.empty()) {
    if (record_mode == "off") {
      options.enabled = false;
    } else if (record_mode == "log") {
      options.enabled = true;
      options.record_raw_video = false;
      options.record_telemetry = true;
    } else if (record_mode == "video") {
      options.enabled = true;
      options.record_raw_video = true;
      options.record_telemetry = true;
    } else {
      throw std::invalid_argument("record-mode must be off, log, or video");
    }
  }

  tools::SessionRecorder recorder(config_path, yaml, options);
  if (!recorder.initialization_error().empty()) {
    tools::logger()->error(
      "[recording] disabled after initialization failure: {}", recorder.initialization_error());
  }
  const auto effective_config =
    recorder.recording_enabled() ? recorder.config_snapshot_path() : config_path;
  const auto run_start = steady_clock::now();
  const auto wall_start = duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();

  const bool headless =
    cli.has("headless") ? cli.get<bool>("headless") : yaml["recognition_headless"].as<bool>(false);
  const int max_frames = cli.get<int>("frames");
  if (max_frames < 0) throw std::invalid_argument("frames must be nonnegative");

  const auto session_id =
    recorder.session_id().empty()
      ? fmt::format("{}_{}", duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count(),
                    "norec")
      : recorder.session_id();
  const auto directory = recorder.directory();
  json metadata = {{"entry", "mt_auto_aim_debug"},
                   {"recording_enabled", recorder.recording_enabled()}};
  if (recorder.recording_enabled()) {
    metadata = build_run_metadata(
      config_path, effective_config, argc, argv, following, video_path, headless, max_frames,
      yaml);
    metadata["started_wall_unix_ns"] = wall_start;
    metadata["started_steady_ns"] = monotonic_ns(run_start);
    metadata["session_id"] = session_id;
    metadata["recording_enabled"] = true;
    metadata["recording_directory"] = directory;
  }

  tools::logger()->info(
    "mt_auto_aim_debug session {} at {} (recording {})", session_id,
    directory.empty() ? std::string("<disabled>") : directory,
    recorder.recording_enabled() ? "enabled" : "disabled");

  if (following) {
    json extra = {{"session_id", session_id}, {"run", metadata}};
    std::string state = "normal";
    try {
      extra.update(run_following(
        effective_config, exiter, recorder, session_id, run_start, max_frames));
    } catch (const std::exception & error) {
      state = "exception";
      extra["failure"] = error.what();
      tools::logger()->error("Following run failed: {}", error.what());
    }
    extra["duration_s"] = duration<double>(steady_clock::now() - run_start).count();
    extra["signal_or_user_stop"] = exiter.exit();
    const auto result = recorder.finish(state, extra);
    const bool recording_ok =
      !recorder.recording_enabled() ||
      (result.contains("recording") && result["recording"].value("complete", false) &&
       !result.contains("status_write_error"));
    if (recorder.recording_enabled() && !recording_ok)
      tools::logger()->warn("Session recorded with drops or errors: {}", directory);
    else if (recorder.recording_enabled())
      tools::logger()->info("Session complete: {}", directory);
    return state == "normal" && recording_ok ? 0 : 1;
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
  std::vector<double> processing_ms;
  processing_ms.reserve(4096);

  try {
    auto_aim::YOLO detector(effective_config, false);
    detector.set_diagnostics(recorder.recording_enabled());
    tools::Plotter plotter("127.0.0.1", 9870, "influx", "recognition");
    cv::VideoCapture source;
    double source_fps = 0;
    double source_frame_count = 0;
    if (!video_path.empty()) {
      if (!source.open(video_path)) throw std::runtime_error("Cannot open video source");
      source_fps = source.get(cv::CAP_PROP_FPS);
      source_frame_count = source.get(cv::CAP_PROP_FRAME_COUNT);
      source_description = {
        {"fps", source_fps > 0 ? json(source_fps) : json(nullptr)},
        {"reported_frames", source_frame_count > 0 ? json(source_frame_count) : json(nullptr)},
        {"reported_metadata_verified", false}};
    } else {
      camera = std::make_unique<io::Camera>(effective_config);
    }
    processing_start = steady_clock::now();
    getrusage(RUSAGE_SELF, &processing_usage_begin);
    const double max_fps = yaml["recognition_max_fps"].as<double>(0);
    if (!std::isfinite(max_fps) || max_fps < 0)
      throw std::invalid_argument("Invalid recognition_max_fps");
    auto next_frame = steady_clock::now();

    while (!exiter.exit() && (max_frames == 0 || processed < static_cast<uint64_t>(max_frames))) {
      if (max_fps > 0) {
        std::this_thread::sleep_until(next_frame);
        next_frame = std::max(next_frame, steady_clock::now()) +
                     duration_cast<steady_clock::duration>(duration<double>(1.0 / max_fps));
      }
      const auto loop_start = steady_clock::now();
      cv::Mat image;
      steady_clock::time_point received;
      json camera_frame = nullptr;
      if (camera) {
        if (!camera->read_for(image, received, camera_frame, 100ms)) {
          ++read_timeouts;
          continue;
        }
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
      const auto armors = detector.detect(image, static_cast<int>(processed));
      const auto detect_end = steady_clock::now();
      const json detections = detections_json(armors);
      const auto loop_ms = duration<double, std::milli>(detect_end - loop_start).count();
      processing_ms.push_back(loop_ms);

      cv::Mat display;
      const bool draw_window = !headless;
      if (draw_window && recorder.recording_enabled()) display = image.clone();
      if (recorder.recording_enabled()) {
        tools::FrameMeta meta;
        meta.frame_id = processed;
        meta.capture_timestamp_ns = monotonic_ns(received);
        meta.process_timestamp_ns = monotonic_ns(detect_end);
        meta.width = image.cols;
        meta.height = image.rows;
        meta.detect_ok = !armors.empty();
        meta.armor_count = static_cast<int>(armors.size());
        meta.target_valid = false;
        meta.process_ms = loop_ms;
        meta.source_kind = video_path.empty() ? "camera" : "video";
        meta.source_video_frame = camera ? -1 : static_cast<std::int64_t>(processed);
        meta.source_video_time_s =
          (!camera && source_fps > 0) ? static_cast<double>(processed) / source_fps : -1;

        json logged = nullptr;
        if (recorder.telemetry_enabled()) {
          logged = {
            {"schema_version", kSchemaVersion},
            {"type", "vision_frame"},
            {"session_id", session_id},
            {"frame_id", processed},
            {"time_s", duration<double>(received - run_start).count()},
            {"timestamps", base_timestamps(session_id, image, monotonic_ns(received),
                                           monotonic_ns(detect_end), camera_frame)},
            {"source",
             {{"kind", camera ? "camera" : "video"},
              {"video_path", camera ? json(nullptr) : json(video_path)},
              {"source_video_frame", camera ? json(nullptr) : json(processed)},
              {"source_video_time_s",
               (!camera && source_fps > 0) ? json(processed / source_fps) : json(nullptr)}}},
            {"image",
             {{"width", image.cols},
              {"height", image.rows},
              {"channels", image.channels()},
              {"encoding", "BGR8"},
              {"is_raw", true}}},
            {"camera", camera_frame},
            {"detector", detector.diagnostics()},
            {"detections", detections},
            {"detection",
             {{"armor_count", static_cast<int>(armors.size())},
              {"detect_ok", !armors.empty()}}},
            {"pnp", nullptr},
            {"tracker", nullptr},
            {"imu", nullptr},
            {"control", nullptr},
            {"coordinate_frames", coordinate_frames()},
            {"timings_ms",
             {{"detect", duration<double, std::milli>(detect_end - detect_start).count()},
              {"loop", loop_ms},
              {"pipeline", loop_ms},
              {"image_age", duration<double, std::milli>(detect_end - received).count()}}}};
        }
        recorder.record_frame(std::move(image), meta, std::move(logged));
      }
      ++processed;

      if (processed % 10 == 0)
        plotter.plot(
          {{"processed_frames", processed},
           {"armor_count", armors.size()},
           {"image_age_ms", duration<double, std::milli>(detect_end - received).count()}});

      if (draw_window) {
        cv::Mat & canvas = display.empty() ? image : display;
        for (const auto & armor : armors) {
          tools::draw_points(canvas, armor.points, {0, 255, 0});
          tools::draw_text(
            canvas,
            fmt::format("{} {:.3f}", auto_aim::ARMOR_NAMES.at(armor.name), armor.confidence),
            armor.center, {0, 255, 0});
        }
        cv::Mat resized;
        cv::resize(canvas, resized, {}, 0.5, 0.5);
        cv::imshow("recognition", resized);
        if (cv::waitKey(1) == 'q') break;
      }
    }
  } catch (const std::exception & error) {
    finish_state = "exception";
    failure = error.what();
    tools::logger()->error("Recognition run failed: {}", failure);
  }
  if (camera) camera_stats = camera->diagnostics();
  if (processing_start != steady_clock::time_point{})
    processing_duration = duration<double>(steady_clock::now() - processing_start).count();
  camera.reset();
  rusage usage{};
  getrusage(RUSAGE_SELF, &usage);
  json extra = {{"session_id", session_id},
                {"run", metadata},
                {"processed_frames", processed},
                {"camera_wait_timeouts", read_timeouts},
                {"camera_stats", camera_stats},
                {"duration_s", duration<double>(steady_clock::now() - run_start).count()},
                {"processing_duration_s", processing_duration},
                {"processing_fps",
                 processing_duration > 0 ? json(processed / processing_duration) : json(nullptr)},
                {"processing_latency_ms", latency_stats(processing_ms)},
                {"failure", failure.empty() ? json(nullptr) : json(failure)},
                {"signal_or_user_stop", exiter.exit()}};
  extra["source_video"] = source_description;
  extra["stop_reason"] = stop_reason;
  extra["resources"] = {
    {"max_rss_kib", usage.ru_maxrss},
    {"process_user_cpu_s", usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6},
    {"process_system_cpu_s", usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6}};
  extra["resources"]["processing_cpu_s"] =
    usage.ru_utime.tv_sec - processing_usage_begin.ru_utime.tv_sec +
    (usage.ru_utime.tv_usec - processing_usage_begin.ru_utime.tv_usec) / 1e6 +
    usage.ru_stime.tv_sec - processing_usage_begin.ru_stime.tv_sec +
    (usage.ru_stime.tv_usec - processing_usage_begin.ru_stime.tv_usec) / 1e6;
  const auto result = recorder.finish(finish_state, extra);
  const bool recording_ok =
    !recorder.recording_enabled() ||
    (result.contains("recording") && result["recording"].value("complete", false) &&
     !result.contains("status_write_error"));
  if (recorder.recording_enabled() && recording_ok)
    tools::logger()->info("Recognition finished: {} frames; session {}", processed, directory);
  else if (recorder.recording_enabled())
    tools::logger()->warn("Recognition session has drops or errors: {}", directory);
  tools::logger()->info("Processing latency_ms: {}", latency_stats(processing_ms).dump());
  return finish_state == "normal" && recording_ok ? 0 : 1;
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
  if (!cli.check()) {
    cli.printErrors();
    return 2;
  }
  return recognition_run(config_path, cli, argc, argv, exiter);
}
