#include <fmt/core.h>

#include <chrono>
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

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }";

using namespace std::chrono;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter("127.0.0.1", 9870, "influx", "vision");
  tools::Recorder recorder(100);  //根据实际帧率调整

  io::CBoard cboard(config_path);
  io::Camera camera(config_path);

  auto_aim::multithread::MultiThreadDetector detector(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);
  auto_aim::multithread::CommandGener commandgener(shooter, aimer, cboard, plotter, true);

  auto detect_thread = std::thread([&]() {
    cv::Mat img;
    std::chrono::steady_clock::time_point t;

    while (!exiter.exit()) {
      camera.read(img, t);
      detector.push(img, t);
    }
  });

  auto mode = io::Mode::idle;
  auto last_mode = io::Mode::idle;

  while (!exiter.exit()) {
    auto t0 = std::chrono::steady_clock::now();
    /// 自瞄核心逻辑
    auto [img, armors, t] = detector.debug_pop();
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
      data["nees"] = target.ekf().data.at("nees");
      data["nis_fail"] = target.ekf().data.at("nis_fail");
      data["nees_fail"] = target.ekf().data.at("nees_fail");
      data["recent_nis_failures"] = target.ekf().data.at("recent_nis_failures");
    }

    // 云台响应情况
    data["gimbal_yaw"] = ypr[0] * 57.3;
    data["gimbal_pitch"] = ypr[1] * 57.3;
    data["bullet_speed"] = cboard.bullet_speed.load();

    tools::draw_text(img, "cyan: detected  green: current model (all plates)  red: future aim", {10, 60}, {255, 255, 255});

    plotter.plot(data);

    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(1);
    if (key == 'q') break;
  }

  detect_thread.join();

  return 0;
}
