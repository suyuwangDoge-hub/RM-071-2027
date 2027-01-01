#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <chrono>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace auto_aim
{
class Shooter
{
public:
  Shooter(const std::string & config_path);

  double judge_distance() const { return judge_distance_; }
  double first_tolerance() const { return first_tolerance_; }
  double second_tolerance() const { return second_tolerance_; }

  bool shoot(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos);

private:
  io::Command last_command_;
  double judge_distance_;
  double first_tolerance_;
  double second_tolerance_;
  bool auto_fire_;
  std::chrono::milliseconds fire_interval_{100};
  std::chrono::milliseconds fire_hold_{20};
  std::chrono::steady_clock::time_point next_shot_{};
  std::chrono::steady_clock::time_point pulse_until_{};
  bool pulse_active_{false};
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP