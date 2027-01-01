#include "shooter.hpp"

#include <chrono>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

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
  const auto interval_ms = yaml["fire_interval_ms"].as<int>(100);
  const auto hold_ms = yaml["fire_hold_ms"].as<int>(20);
  if (interval_ms <= 0 || hold_ms <= 0 || hold_ms > interval_ms)
    throw std::invalid_argument("fire_interval_ms/fire_hold_ms must be positive and hold <= interval");
  fire_interval_ = std::chrono::milliseconds(interval_ms);
  fire_hold_ = std::chrono::milliseconds(hold_ms);
}

bool Shooter::shoot(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos)
{
  if (!command.control || targets.empty() || !auto_fire_) {
    pulse_active_ = false;
    return false;
  }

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
    last_command_ = command;
    const auto now = std::chrono::steady_clock::now();
    if (pulse_active_) {
      if (now < pulse_until_) return true;
      pulse_active_ = false;
    }
    if (now < next_shot_) return false;
    pulse_active_ = true;
    pulse_until_ = now + fire_hold_;
    next_shot_ = now + fire_interval_;
    return true;
  }

  pulse_active_ = false;
  last_command_ = command;
  return false;
}

}  // namespace auto_aim