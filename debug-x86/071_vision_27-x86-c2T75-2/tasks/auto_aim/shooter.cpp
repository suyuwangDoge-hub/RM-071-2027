#include "shooter.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

#include "precise_fire_geometry.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Shooter::Shooter(const std::string & config_path) : last_command_{false, false, 0, 0}
{
  auto yaml = YAML::LoadFile(config_path);
  first_tolerance_ = yaml["first_tolerance"].as<double>() / 57.3;    // degree to rad
  second_tolerance_ = yaml["second_tolerance"].as<double>() / 57.3;  // degree to rad
  judge_distance_ = yaml["judge_distance"].as<double>();
  auto_fire_ = yaml["auto_fire"].as<bool>();
  const auto precise_fire = yaml["precise_fire"];
  if (precise_fire) {
    precise_fire_enabled_ = precise_fire["enabled"].as<bool>(false);
    precise_alignment_tolerance_ =
      precise_fire["alignment_tolerance_deg"].as<double>(6.0) / 57.3;
    precise_gimbal_tolerance_ = precise_fire["gimbal_tolerance_deg"].as<double>(2.0) / 57.3;
    precise_command_tolerance_ = precise_fire["command_tolerance_deg"].as<double>(1.0) / 57.3;
    precise_vertical_tolerance_ = precise_fire["vertical_tolerance_m"].as<double>(0.06);
    precise_fire_pulse_s_ = precise_fire["fire_pulse_ms"].as<double>(4.0) / 1000.0;
    precise_settle_time_s_ = precise_fire["settle_time_s"].as<double>(0.15);
    precise_min_fire_interval_s_ =
      precise_fire["min_fire_interval_s"].as<double>(0.0);
  }
  if (
    !std::isfinite(precise_alignment_tolerance_) || precise_alignment_tolerance_ <= 0 ||
    precise_alignment_tolerance_ >= 1.4 || !std::isfinite(precise_gimbal_tolerance_) ||
    precise_gimbal_tolerance_ <= 0 || !std::isfinite(precise_command_tolerance_) ||
    precise_command_tolerance_ <= 0 || !std::isfinite(precise_vertical_tolerance_) ||
    precise_vertical_tolerance_ <= 0 || !std::isfinite(precise_fire_pulse_s_) ||
    precise_fire_pulse_s_ < 0 || precise_fire_pulse_s_ > 0.1 ||
    !std::isfinite(precise_settle_time_s_) || precise_settle_time_s_ < 0 ||
    precise_settle_time_s_ > 2.0 || !std::isfinite(precise_min_fire_interval_s_) ||
    precise_min_fire_interval_s_ < 0 || precise_min_fire_interval_s_ > 5.0)
    throw std::invalid_argument(
      "Shooter precise_fire tolerances, pulse, or minimum fire interval are invalid");
}

bool Shooter::shoot(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos,
  bool observation_fresh)
{
  const auto now = std::chrono::steady_clock::now();
  const bool allow_fire = auto_fire_ && observation_fresh;
  precise_debug_ = {};
  precise_debug_.center_aim = aimer.debug.center_aim;
  precise_debug_.alignment_tolerance_rad = precise_alignment_tolerance_;

  if (!command.control || targets.empty()) {
    reset_precise_fire();
    return false;
  }

  // 原模式在 auto_fire=false 时完全不进入判定，保持旧行为；精准模式仍需
  // 计算对齐/收敛调试量，方便在安全状态下观察“本应何时开火”。
  if (!auto_fire_ && !aimer.debug.center_aim) {
    reset_precise_fire();
    return false;
  }

  bool fired = false;
  if (precise_fire_enabled_ && aimer.debug.center_aim) {
    fired = shoot_precise(command, aimer, targets, gimbal_pos, now, allow_fire);
  } else if (precise_fire_enabled_) {
    // 精准模式不再回退旧装甲瞄准，也不让旧 Shooter 在回退帧连续发弹。
    reset_precise_fire();
    fired = false;
  } else {
    reset_precise_fire();
    fired = allow_fire && shoot_armor_aim(command, aimer, targets, gimbal_pos);
  }
  last_command_ = command;
  has_last_command_ = true;
  return fired;
}

bool Shooter::shoot_armor_aim(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos)
{
  auto target_x = targets.front().ekf_x()[0];
  auto target_y = targets.front().ekf_x()[2];
  auto tolerance = std::sqrt(tools::square(target_x) + tools::square(target_y)) > judge_distance_
                     ? second_tolerance_
                     : first_tolerance_;
  // tools::logger()->debug("d(command.yaw) is {:.4f}", std::abs(last_command_.yaw - command.yaw));
  if (
    std::abs(last_command_.yaw - command.yaw) < tolerance * 2 &&  //此时认为command突变不应该射击
    std::abs(gimbal_pos[0] - last_command_.yaw) < tolerance &&    //应该减去上一次command的yaw值
    aimer.debug_aim_point.valid) {
    return true;
  }

  return false;
}

bool Shooter::shoot_precise(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos,
  std::chrono::steady_clock::time_point now, bool allow_fire)
{
  auto & debug = precise_debug_;
  const auto & target = targets.front();
  debug.min_fire_interval_s = precise_min_fire_interval_s_;
  if (precise_has_fire_time_)
    debug.since_last_fire_s = tools::delta_time(now, precise_last_fire_time_);

  if (!precise_has_target_ || target.name != precise_target_name_) {
    reset_precise_fire();
    precise_has_target_ = true;
    precise_target_name_ = target.name;
  }
  if (precise_center_since_ == std::chrono::steady_clock::time_point{})
    precise_center_since_ = now;
  debug.center_age_s = tools::delta_time(now, precise_center_since_);
  debug.settled = debug.center_age_s >= precise_settle_time_s_;
  if (has_last_command_) {
    debug.command_yaw_delta_rad = tools::limit_rad(command.yaw - last_command_.yaw);
    debug.command_pitch_delta_rad = command.pitch - last_command_.pitch;
    debug.gimbal_yaw_error_rad = tools::limit_rad(gimbal_pos[0] - last_command_.yaw);
    debug.gimbal_pitch_error_rad = gimbal_pos[1] - last_command_.pitch;
  }

  // 一个装甲板只放行一次；等待中的触发按脉冲宽度保持，期间不重复判定新板。
  if (precise_has_fired_ && now < precise_fire_until_) {
    debug.armor_id = precise_nearest_armor_id_;
    debug.nearest_armor_id = precise_nearest_armor_id_;
    debug.last_fired_armor_id = precise_last_fired_armor_id_;
    debug.already_fired = true;
    debug.ready = true;
    debug.fired = true;
    return true;
  }

  auto converged_target = target;
  debug.converged = converged_target.convergened() && !converged_target.diverged();
  if (!debug.converged || !aimer.debug_aim_point.valid || aimer.debug.status != 3) return false;

  const auto hit_time = aimer.debug.prediction_time;
  if (hit_time <= target.timestamp()) return false;
  debug.predicted_hit_latency_s = tools::delta_time(hit_time, now);

  // 复用 EKF：把同一份目标状态外推到 Aimer 解出的“预计命中时刻”。
  auto predicted_target = target;
  predicted_target.predict(hit_time);
  const auto armors = predicted_target.armor_xyza_list();
  const auto x = predicted_target.ekf_x();
  const auto & aim = aimer.debug_aim_point.xyza;
  const Eigen::Vector2d center(x[0], x[2]);
  const auto alignment = evaluate_center_line_alignment(
    armors, center, aim.z(), precise_alignment_tolerance_, precise_vertical_tolerance_);

  if (alignment.nearest_armor < 0) return false;
  if (alignment.nearest_armor != precise_nearest_armor_id_) {
    // 中心线左侧最近的装甲板换了，当前这块板重新获得一次开火资格。
    precise_has_fired_ = false;
    precise_nearest_armor_id_ = alignment.nearest_armor;
  }

  debug.armor_id = alignment.nearest_armor;
  debug.nearest_armor_id = alignment.nearest_armor;
  debug.last_fired_armor_id = precise_last_fired_armor_id_;
  debug.alignment_error_rad =
    alignment.aligned ? alignment.aligned_error_rad : alignment.nearest_error_rad;
  debug.z_error_m = alignment.z_error_m;
  debug.aligned = alignment.aligned;
  debug.already_fired = precise_has_fired_;
  if (!alignment.aligned || precise_has_fired_) return false;

  debug.command_stable = has_last_command_ &&
                         std::abs(debug.command_yaw_delta_rad) <= precise_command_tolerance_ &&
                         std::abs(debug.command_pitch_delta_rad) <= precise_command_tolerance_;
  // 按 2027-01-02 要求，精准开火的云台反馈只判断 yaw。
  // pitch 误差仍写入诊断，但不再作为 gimbal_ready 的门限。
  debug.gimbal_ready =
    has_last_command_ &&
    std::abs(debug.gimbal_yaw_error_rad) <= precise_gimbal_tolerance_;
  debug.ready = debug.settled && debug.command_stable && debug.gimbal_ready;
  if (!debug.ready || !allow_fire) return false;
  if (
    precise_min_fire_interval_s_ > 0 && precise_has_fire_time_ &&
    debug.since_last_fire_s < precise_min_fire_interval_s_) {
    debug.interval_blocked = true;
    return false;
  }

  precise_has_fired_ = true;
  precise_last_fired_armor_id_ = alignment.aligned_armor;
  precise_last_fire_time_ = now;
  precise_has_fire_time_ = true;
  precise_fire_until_ =
    now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(precise_fire_pulse_s_));
  debug.last_fired_armor_id = precise_last_fired_armor_id_;
  debug.fired = true;
  return true;
}

void Shooter::reset_precise_fire()
{
  precise_has_target_ = false;
  precise_has_fired_ = false;
  precise_target_name_ = ArmorName::not_armor;
  precise_nearest_armor_id_ = -1;
  precise_last_fired_armor_id_ = -1;
  precise_fire_until_ = {};
  precise_center_since_ = {};
  // 最小开火间隔跨目标切换和短暂丢跟踪保留，不能通过复位绕过。
}

}  // namespace auto_aim
