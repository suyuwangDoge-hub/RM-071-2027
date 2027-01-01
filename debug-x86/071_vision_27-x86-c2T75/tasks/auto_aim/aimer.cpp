#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <vector>
#include <stdexcept>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
Aimer::Aimer(const std::string & config_path)
: left_yaw_offset_(std::nullopt), right_yaw_offset_(std::nullopt)
{
  auto yaml = YAML::LoadFile(config_path);
  yaw_offset_.store(yaml["yaw_offset"].as<double>() / 57.3);      // degree to rad
  pitch_offset_.store(yaml["pitch_offset"].as<double>() / 57.3);  // degree to rad
  comming_angle_ = yaml["comming_angle"].as<double>() / 57.3;  // degree to rad
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;  // degree to rad
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_ = yaml["low_speed_delay_time"].as<double>();
  decision_speed_ = yaml["decision_speed"].as<double>();
  if (!std::isfinite(yaw_offset_.load()) || !std::isfinite(pitch_offset_.load()) ||
      !std::isfinite(comming_angle_) || !std::isfinite(leaving_angle_) ||
      !std::isfinite(decision_speed_) || !std::isfinite(high_speed_delay_time_) ||
      !std::isfinite(low_speed_delay_time_) || high_speed_delay_time_ < 0 ||
      low_speed_delay_time_ < 0)
    throw std::invalid_argument("Aimer angles, speed threshold and non-negative delays must be finite");
  if (yaml["left_yaw_offset"].IsDefined() && yaml["right_yaw_offset"].IsDefined()) {
    left_yaw_offset_ = yaml["left_yaw_offset"].as<double>() / 57.3;    // degree to rad
    right_yaw_offset_ = yaml["right_yaw_offset"].as<double>() / 57.3;  // degree to rad
    tools::logger()->info("[Aimer] successfully loading shootmode");
  }
}

void Aimer::set_offsets_deg(double yaw_deg, double pitch_deg)
{
  if (!std::isfinite(yaw_deg) || !std::isfinite(pitch_deg))
    throw std::invalid_argument("Aimer offsets must be finite");
  yaw_offset_.store(yaw_deg / 57.3);
  pitch_offset_.store(pitch_deg / 57.3);
}

double Aimer::yaw_offset_deg() const { return yaw_offset_.load() * 57.3; }

double Aimer::pitch_offset_deg() const { return pitch_offset_.load() * 57.3; }

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  debug_aim_point = {};
  debug = {};
  debug.image_time = timestamp;
  debug.raw_bullet_speed = bullet_speed;
  if (targets.empty()) {
    lock_.reset();
    return {false, false, 0, 0};
  }
  auto target = targets.front();
  if (lock_ && (!target.jumped || lock_->name != target.name || lock_->type != target.armor_type))
    lock_.reset();

  auto ekf = target.ekf();
  debug.high_speed_branch = target.ekf_x()[7] > decision_speed_;
  double delay_time = debug.high_speed_branch ? high_speed_delay_time_ : low_speed_delay_time_;
  debug.delay_s = delay_time;

  if (!std::isfinite(bullet_speed) || bullet_speed < 14) {
    bullet_speed = 23;
    debug.speed_fallback = true;
  }
  debug.used_bullet_speed = bullet_speed;

  // 考虑detecor和tracker所消耗的时间，此外假设aimer的用时可忽略不计
  auto future = timestamp;
  if (to_now) {
    double dt;
    dt = tools::delta_time(std::chrono::steady_clock::now(), timestamp) + delay_time;
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  else {
    auto dt = 0.005 + delay_time;  //detector-aimer耗时0.005+发弹延时0.1
    // tools::logger()->info("dt is {:.4f} second", dt);
    future += std::chrono::microseconds(int(dt * 1e6));
    target.predict(future);
  }

  debug.base_time = future;
  // 初选和迭代都只参考上一次的锁定结果，不能提前锁住初选的板。
  int selected_id = -1;
  auto aim_point0 = choose_aim_point(target, selected_id);
  debug_aim_point = aim_point0;
  if (!aim_point0.valid) {
    debug.status = 1;
    // tools::logger()->debug("Invalid aim_point0.");
    return {false, false, 0, 0};
  }

  Eigen::Vector3d xyz0 = aim_point0.xyza.head(3);
  auto d0 = std::sqrt(xyz0[0] * xyz0[0] + xyz0[1] * xyz0[1]);
  tools::Trajectory trajectory0(bullet_speed, d0, xyz0[2]);
  if (trajectory0.unsolvable) {
    debug.status = 2;
    tools::logger()->debug(
      "[Aimer] Unsolvable trajectory0: {:.2f} {:.2f} {:.2f}", bullet_speed, d0, xyz0[2]);
    debug_aim_point.valid = false;
    return {false, false, 0, 0};
  }

  // 迭代求解飞行时间 (最多10次，收敛条件：相邻两次fly_time差 <0.001)
  bool converged = false;
  double prev_fly_time = trajectory0.fly_time;
  tools::Trajectory current_traj = trajectory0;
  std::vector<Target> iteration_target(10, target);  // 创建10个目标副本用于迭代预测

  for (int iter = 0; iter < 10; ++iter) {
    // 预测目标在 future + prev_fly_time 时刻的位置
    auto predict_time = future + std::chrono::microseconds(static_cast<int>(prev_fly_time * 1e6));
    debug.prediction_time = predict_time;
    iteration_target[iter].predict(predict_time);

    // 计算瞄准点
    auto aim_point = choose_aim_point(iteration_target[iter], selected_id);
    debug_aim_point = aim_point;
    if (!aim_point.valid) {
      debug.status = 1;
      return {false, false, 0, 0};
    }

    // 计算新弹道
    Eigen::Vector3d xyz = aim_point.xyza.head(3);
    double d = std::sqrt(xyz.x() * xyz.x() + xyz.y() * xyz.y());
    current_traj = tools::Trajectory(bullet_speed, d, xyz.z());

    // 检查弹道是否可解
    if (current_traj.unsolvable) {
      debug.status = 2;
      tools::logger()->debug(
        "[Aimer] Unsolvable trajectory in iter {}: speed={:.2f}, d={:.2f}, z={:.2f}", iter + 1,
        bullet_speed, d, xyz.z());
      debug_aim_point.valid = false;
      return {false, false, 0, 0};
    }

    // 检查收敛条件
    if (std::abs(current_traj.fly_time - prev_fly_time) < 0.001) {
      converged = true;
      break;
    }
    prev_fly_time = current_traj.fly_time;
  }

  // 只记录最后一次预测选出的普通目标装甲板。
  if (selected_id >= 0)
    lock_ = ArmorLock{target.name, target.armor_type, selected_id};
  else
    lock_.reset();

  // 计算最终角度
  Eigen::Vector3d final_xyz = debug_aim_point.xyza.head(3);
  const double yaw_before_offset = std::atan2(final_xyz.y(), final_xyz.x());
  const double pitch_before_offset = -current_traj.pitch;
  debug.pre_comp_yaw_rad = yaw_before_offset;
  debug.pre_comp_pitch_rad = pitch_before_offset;
  double yaw = yaw_before_offset + yaw_offset_.load();
  debug.fly_time_s = current_traj.fly_time;
  debug.status = 3;
  double pitch = -(current_traj.pitch + pitch_offset_.load());  //世界坐标系下pitch向上为负
  return {true, false, yaw, pitch};
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  io::ShootMode shoot_mode, bool to_now)
{
  double yaw_offset;
  if (shoot_mode == io::left_shoot && left_yaw_offset_.has_value()) {
    yaw_offset = left_yaw_offset_.value();
  } else if (shoot_mode == io::right_shoot && right_yaw_offset_.has_value()) {
    yaw_offset = right_yaw_offset_.value();
  } else {
    yaw_offset = yaw_offset_.load();
  }

  auto command = aim(targets, timestamp, bullet_speed, to_now);
  command.yaw = command.yaw - yaw_offset_.load() + yaw_offset;

  return command;
}

AimPoint Aimer::choose_aim_point(const Target & target, int & selected_id) const
{
  selected_id = -1;
  Eigen::VectorXd ekf_x = target.ekf_x();
  std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
  auto armor_num = armor_xyza_list.size();
  // 如果装甲板未发生过跳变，则只有当前装甲板的位置已知
  if (!target.jumped) return {true, armor_xyza_list[0]};

  // 整车旋转中心的球坐标yaw
  auto center_yaw = std::atan2(ekf_x[2], ekf_x[0]);

  // 如果delta_angle为0，则该装甲板中心和整车中心的连线在世界坐标系的xy平面过原点
  std::vector<double> delta_angle_list;
  for (int i = 0; i < armor_num; i++) {
    auto delta_angle = tools::limit_rad(armor_xyza_list[i][3] - center_yaw);
    delta_angle_list.emplace_back(delta_angle);
  }

  // 不考虑小陀螺
  if (std::abs(target.ekf_x()[8]) <= 2 && target.name != ArmorName::outpost) {
    // 在预测时刻比较与车体正对方向的偏角。旧板也必须在原有候选范围内。
    constexpr double switch_margin = 5.0 * CV_PI / 180.0;
    int best_id = -1;
    double best_error = std::numeric_limits<double>::infinity();
    double locked_error = std::numeric_limits<double>::infinity();
    for (int i = 0; i < armor_num; i++) {
      const double error = std::abs(delta_angle_list[i]);
      if (!std::isfinite(error) || error > 60 / 57.3) continue;
      if (lock_ && i == lock_->id) locked_error = error;
      if (error < best_error) {
        best_id = i;
        best_error = error;
      }
    }
    if (best_id < 0) {
      tools::logger()->warn("Empty id list!");
      return {false, armor_xyza_list[0]};
    }

    // 两块板偏角接近时保留旧板，新板领先超过 5° 或旧板失效时立即切换。
    selected_id = (lock_ && locked_error <= best_error + switch_margin) ? lock_->id : best_id;
    return {true, armor_xyza_list[selected_id]};
  }

  double coming_angle, leaving_angle;
  if (target.name == ArmorName::outpost) {
    coming_angle = 70 / 57.3;
    leaving_angle = 30 / 57.3;
  } else {
    coming_angle = comming_angle_;
    leaving_angle = leaving_angle_;
  }

  // 在小陀螺时，一侧的装甲板不断出现，另一侧的装甲板不断消失，显然前者被打中的概率更高
  for (int i = 0; i < armor_num; i++) {
    if (std::abs(delta_angle_list[i]) > coming_angle) continue;
    if (ekf_x[7] > 0 && delta_angle_list[i] < leaving_angle) return {true, armor_xyza_list[i]};
    if (ekf_x[7] < 0 && delta_angle_list[i] > -leaving_angle) return {true, armor_xyza_list[i]};
  }

  return {false, armor_xyza_list[0]};
}

}  // namespace auto_aim
