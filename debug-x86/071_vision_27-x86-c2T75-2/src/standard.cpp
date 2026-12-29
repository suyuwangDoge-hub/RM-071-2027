#include <fmt/core.h>

#include <chrono>
#include <cstdlib>
#include <string>

#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/session_recorder.hpp"

using namespace std::chrono;
using json = nlohmann::json;

namespace
{
constexpr int kSchemaVersion = 1;

std::int64_t monotonic_ns(steady_clock::time_point t = steady_clock::now())
{
  return duration_cast<nanoseconds>(t.time_since_epoch()).count();
}

json number_or_null(double value) { return std::isfinite(value) ? json(value) : json(nullptr); }

json vector_json(const Eigen::Vector3d & value)
{
  return {number_or_null(value[0]), number_or_null(value[1]), number_or_null(value[2])};
}

json vector4_json(const Eigen::Vector4d & value)
{
  return {number_or_null(value[0]), number_or_null(value[1]), number_or_null(value[2]),
          number_or_null(value[3])};
}

json points_json(const std::vector<cv::Point2f> & points)
{
  json result = json::array();
  for (const auto & point : points) result.push_back({point.x, point.y});
  return result;
}

std::string shell_quote(const std::string & text)
{
  std::string result = "'";
  for (char c : text) result += c == '\'' ? "'\\''" : std::string(1, c);
  return result + "'";
}
}  // namespace

const std::string keys =
  "{help h usage ? |      | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }";

// 2027 干净版 standard：
//   - 无显示窗口、无 PlotJuggler 遥测（去掉所有 debug）
//   - 完整流程：相机 -> IMU/反馈接收 -> YOLO -> Tracker -> Aimer -> Shooter -> 向下位机发送命令
//   - 全量记录：时间、上位机发送数据、调参中间量、下位机反馈、每一步耗时（复用 debug 线的
//     tools::SessionRecorder，输出 records/<session>/）
//   - 退出时自动调用 check_session.py + session_to_package.py，生成 auto_runs/AutoTuning_<id>.zip
//     供 AutoAimWorkbench 导入
int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  auto yaml = YAML::LoadFile(config_path);

  // ---- 全量会话录制（默认开启，配置见 standard3.yaml 的 session_recording 块）----
  tools::SessionRecorder::Options recorder_options;
  try {
    recorder_options = tools::SessionRecorder::options_from_yaml(yaml);
  } catch (const std::exception & error) {
    tools::logger()->error("[recording] invalid session_recording config: {}", error.what());
    recorder_options.enabled = false;
  }
  tools::SessionRecorder recorder(config_path, yaml, recorder_options);
  const std::string session_id = recorder.session_id();
  const std::string session_dir = recorder.directory();
  tools::logger()->info("Session recording: enabled={} session={} dir={}",
                        recorder.recording_enabled(), session_id, session_dir);

  io::CBoard cboard(config_path);
  io::Camera camera(config_path);

  // 干净流程：YOLO debug=false（不建检测窗口），不构造 Plotter。
  auto_aim::YOLO detector(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);

  const auto run_start = steady_clock::now();
  std::uint64_t frame_id = 0;

  auto mode = io::Mode::idle;
  auto last_mode = io::Mode::idle;

  recorder.event("run_start", {{"session_id", session_id}, {"config", config_path}});

  while (!exiter.exit()) {
    const auto loop_start = steady_clock::now();

    cv::Mat img;
    steady_clock::time_point t;
    camera.read(img, t);
    const auto camera_read_end = steady_clock::now();

    Eigen::Quaterniond q = cboard.imu_at(t - 2ms);
    mode = cboard.mode.load();
    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", io::MODES[mode]);
      last_mode = mode;
    }

    solver.set_R_gimbal2world(q);
    Eigen::Vector3d ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    auto armors = detector.detect(img);
    const auto detect_end = steady_clock::now();

    auto targets = tracker.track(armors, t);
    const auto track_end = steady_clock::now();

    auto command = aimer.aim(targets, t, cboard.bullet_speed);
    command.shoot = command.control && shooter.shoot(command, aimer, targets, ypr);
    const auto aim_end = steady_clock::now();

    cboard.send(command);
    const auto send_end = steady_clock::now();

    if (recorder.recording_enabled()) {
      // ---- 逐帧全量数据（时间 / 中间量 / TX / RX / 各步耗时）----
      json detections = json::array();
      std::size_t detection_id = 0;
      for (const auto & armor : armors) {
        cv::Rect box = cv::boundingRect(armor.points);
        detections.push_back({
          {"detection_id", detection_id++},
          {"name", auto_aim::ARMOR_NAMES.at(armor.name)},
          {"color", auto_aim::COLORS.at(armor.color)},
          {"type", auto_aim::ARMOR_TYPES.at(armor.type)},
          {"yolo_score", armor.confidence},
          {"corner_scores", nullptr},
          {"corners_xy", points_json(armor.points)},
          {"bbox_xywh", {box.x, box.y, box.width, box.height}},
          {"bbox_definition", "axis_aligned_bounds_of_final_corners"},
        });
      }

      json tracker_payload = {{"state", tracker.state()},
                              {"target_valid", !targets.empty()},
                              {"target_count", targets.size()}};
      json model_reprojections = json::array();
      if (!targets.empty()) {
        const auto & target = targets.front();
        const auto x = target.ekf_x();
        const Eigen::Vector3d center_world{x[0], x[2], x[4]};

        const auto armor_xyza_list = target.armor_xyza_list();
        for (std::size_t i = 0; i < armor_xyza_list.size(); ++i) {
          const auto & xyza = armor_xyza_list[i];
          auto image_points =
            solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
          model_reprojections.push_back({{"model_armor_id", i},
                                         {"xyza_in_world", vector4_json(xyza)},
                                         {"corners_xy", points_json(image_points)}});
        }

        json ekf_x_values = json::array();
        for (int i = 0; i < x.size(); ++i) ekf_x_values.push_back(number_or_null(x[i]));
        json P_diag = json::array();
        for (int i = 0; i < target.ekf().P.rows(); ++i)
          P_diag.push_back(number_or_null(target.ekf().P(i, i)));

        tracker_payload["target"] = {
          {"name", auto_aim::ARMOR_NAMES.at(target.name)},
          {"type", auto_aim::ARMOR_TYPES.at(target.armor_type)},
          {"last_id", target.last_id},
          {"jumped", target.jumped},
          {"isinit", target.isinit},
          {"state_timestamp_ns", monotonic_ns(target.timestamp())},
          {"center_xyz_in_world_m", vector_json(center_world)},
          {"center_velocity_world_mps",
           {number_or_null(x[1]), number_or_null(x[3]), number_or_null(x[5])}},
          {"yaw_rad", number_or_null(x[6])},
          {"yaw_rate_rad_s", number_or_null(x[7])},
          {"radius_m", number_or_null(x[8])},
          {"alternating_radius_delta_m", number_or_null(x[9])},
          {"height_delta_m", number_or_null(x[10])},
          {"model_armors", model_reprojections}};

        tracker_payload["ekf"] = {
          {"state_order", {"x", "vx", "y", "vy", "z", "vz", "a", "w", "r", "l", "h"}},
          {"x", ekf_x_values},
          {"P_diag", P_diag},
          {"residual_yaw", number_or_null(target.ekf().data.at("residual_yaw"))},
          {"residual_pitch", number_or_null(target.ekf().data.at("residual_pitch"))},
          {"residual_distance", number_or_null(target.ekf().data.at("residual_distance"))},
          {"residual_angle", number_or_null(target.ekf().data.at("residual_angle"))},
          {"nis", number_or_null(target.ekf().data.at("nis"))},
          {"nis_fail", number_or_null(target.ekf().data.at("nis_fail"))},
          {"recent_nis_failures", number_or_null(target.ekf().data.at("recent_nis_failures"))}};
      }

      // Aimer 调参中间量
      const auto & aim_debug = aimer.debug;
      json aimer_payload = {
        {"status", aim_debug.status},
        {"raw_bullet_speed_mps", number_or_null(aim_debug.raw_bullet_speed)},
        {"used_bullet_speed_mps", number_or_null(aim_debug.used_bullet_speed)},
        {"speed_fallback", aim_debug.speed_fallback},
        {"delay_s", number_or_null(aim_debug.delay_s)},
        {"fly_time_s", number_or_null(aim_debug.fly_time_s)},
        {"high_speed_branch", aim_debug.high_speed_branch},
        {"image_time_ns", monotonic_ns(aim_debug.image_time)},
        {"prediction_time_ns", monotonic_ns(aim_debug.prediction_time)},
      };
      aimer_payload["selected_plate"] =
        aimer.debug_aim_point.valid ? json{{"xyza", vector4_json(aimer.debug_aim_point.xyza)}}
                                    : json(nullptr);

      json logged = {
        {"schema_version", kSchemaVersion},
        {"type", "vision_frame"},
        {"session_id", session_id},
        {"frame_id", frame_id},
        {"time_s", duration<double>(t - run_start).count()},
        {"timestamps",
         {{"host_receive_ns", monotonic_ns(t)},
          {"process_done_ns", monotonic_ns(send_end)},
          {"quaternion_time_ns", monotonic_ns(t - 2ms)}}},
        {"image",
         {{"width", img.cols},
          {"height", img.rows},
          {"channels", img.channels()},
          {"encoding", "BGR8"},
          {"is_raw", true}}},
        {"detections", detections},
        {"tracker", tracker_payload},
        {"imu",
         {{"quaternion_wxyz", {q.w(), q.x(), q.y(), q.z()}},
          {"ypr_rad", vector_json(ypr)},
          {"quaternion_minus_image_ns", -2000000}}},
        {"aimer", aimer_payload},
        {"control",
         {{"command",
           {{"control", command.control},
            {"shoot", command.shoot},
            {"yaw_rad", command.yaw},
            {"pitch_rad", command.pitch},
            {"horizon_distance_m", command.horizon_distance}}}}},
        {"communication", cboard.status()},
        {"timings_ms",
         {{"camera_wait", duration<double, std::milli>(camera_read_end - loop_start).count()},
          {"detect", duration<double, std::milli>(detect_end - camera_read_end).count()},
          {"track", duration<double, std::milli>(track_end - detect_end).count()},
          {"aim", duration<double, std::milli>(aim_end - track_end).count()},
          {"send", duration<double, std::milli>(send_end - aim_end).count()},
          {"loop", duration<double, std::milli>(send_end - loop_start).count()},
          {"image_age", duration<double, std::milli>(send_end - t).count()}}},
      };

      tools::FrameMeta meta;
      meta.frame_id = frame_id;
      meta.capture_timestamp_ns = monotonic_ns(t);
      meta.process_timestamp_ns = monotonic_ns(send_end);
      meta.width = img.cols;
      meta.height = img.rows;
      meta.detect_ok = !armors.empty();
      meta.armor_count = static_cast<int>(armors.size());
      meta.target_valid = !targets.empty();
      meta.process_ms = duration<double, std::milli>(send_end - loop_start).count();
      meta.source_kind = "camera";

      recorder.record_frame(std::move(img), meta, std::move(logged));
    }

    ++frame_id;
  }

  // ---- 收尾：完成录制并导出工作台压缩包 ----
  json finish_result = recorder.finish("normal", {{"processed_frames", frame_id}});
  tools::logger()->info("Session {} finished: {}", session_id, finish_result.dump());

  int package_rc = -1;
  if (!session_dir.empty()) {
    const std::string check_cmd = "python3 tools/check_session.py " + shell_quote(session_dir);
    const int check_rc = std::system(check_cmd.c_str());

    const std::string package_cmd = "python3 tools/session_to_package.py --session " +
                                    shell_quote(session_dir) + " --cal " + shell_quote(config_path) +
                                    " --out auto_runs";
    package_rc = std::system(package_cmd.c_str());
    tools::logger()->info("Workbench package export: check_rc={} package_rc={}", check_rc,
                          package_rc);
  }

  return package_rc == 0 ? 0 : 1;
}
