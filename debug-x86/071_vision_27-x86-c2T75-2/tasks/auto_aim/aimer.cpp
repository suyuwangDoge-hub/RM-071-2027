#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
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
  const auto precise_fire = yaml["precise_fire"];
  if (precise_fire) {
    center_aim_enabled_ = precise_fire["enabled"].as<bool>(false);
    center_aim_min_speed_ = precise_fire["min_angular_speed"].as<double>(8.0);
  }
  if (!std::isfinite(yaw_offset_.load()) || !std::isfinite(pitch_offset_.load()) ||
      !std::isfinite(comming_angle_) || !std::isfinite(leaving_angle_) ||
      !std::isfinite(decision_speed_) || !std::isfinite(high_speed_delay_time_) ||
      !std::isfinite(low_speed_delay_time_) || high_speed_delay_time_ < 0 ||
      low_speed_delay_time_ < 0 || !std::isfinite(center_aim_min_speed_) ||
      center_aim_min_speed_ < 0)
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
  if (targets.empty()) return {false, false, 0, 0};
  auto target = targets.front();
  const bool center_aim =
    center_aim_enabled_ && target.armor_num() == 4 &&
    std::abs(target.ekf_x()[7]) >= center_aim_min_speed_;
  debug.center_aim = center_aim;
  // 精准模式只保留中心瞄准；低转速、非四装甲或其它不满足条件的目标保持当前姿态，
  // 不再回退到原装甲板瞄准。显式关闭 precise_fire.enabled 时才走旧瞄法。
  if (center_aim_enabled_ && !center_aim) {
    debug.status = 0;
    return {false, false, 0, 0};
  }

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
  auto aim_point0 = center_aim ? choose_center_aim_point(target) : choose_aim_point(target);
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
    auto aim_point = center_aim ? choose_center_aim_point(iteration_target[iter])
                                : choose_aim_point(iteration_target[iter]);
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

AimPoint Aimer::choose_center_aim_point(const Target & target) const
{
  const Eigen::VectorXd ekf_x = target.ekf_x();
  const auto armors = target.armor_xyza_list();
  if (armors.empty()) return {};

  // 车体旋转中心到云台的方向就是正前方装甲板的相位；取该板的高度，
  // 横向仍保持在车体中心，而不是跟踪某块装甲板的未来点位。
  const double center_yaw = std::atan2(ekf_x[2], ekf_x[0]);
  int front_id = 0;
  double min_error = 1e9;
  for (std::size_t i = 0; i < armors.size(); ++i) {
    const double error = std::abs(tools::limit_rad(armors[i][3] - center_yaw));
    if (error < min_error) {
      min_error = error;
      front_id = static_cast<int>(i);
    }
  }

  return {
    true,
    Eigen::Vector4d{ekf_x[0], ekf_x[2], armors[front_id][2], armors[front_id][3]}};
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

AimPoint Aimer::choose_aim_point(const Target & target)
{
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
    // 选择在可射击范围内的装甲板
    std::vector<int> id_list;
    for (int i = 0; i < armor_num; i++) {
      if (std::abs(delta_angle_list[i]) > 60 / 57.3) continue;
      id_list.push_back(i);
    }
    // 绝无可能
    if (id_list.empty()) {
      tools::logger()->warn("Empty id list!");
      return {false, armor_xyza_list[0]};
    }

    // 锁定模式：防止在两个都呈45度的装甲板之间来回切换
    if (id_list.size() > 1) {
      int id0 = id_list[0], id1 = id_list[1];

      // 未处于锁定模式时，选择delta_angle绝对值较小的装甲板，进入锁定模式
      if (lock_id_ != id0 && lock_id_ != id1)
        lock_id_ = (std::abs(delta_angle_list[id0]) < std::abs(delta_angle_list[id1])) ? id0 : id1;

      return {true, armor_xyza_list[lock_id_]};
    }

    // 只有一个装甲板在可射击范围内时，退出锁定模式
    lock_id_ = -1;
    return {true, armor_xyza_list[id_list[0]]};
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
