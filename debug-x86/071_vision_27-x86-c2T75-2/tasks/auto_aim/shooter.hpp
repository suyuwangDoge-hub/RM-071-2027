#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <chrono>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace auto_aim
{

struct PreciseFireDebug
{
  bool center_aim = false;
  bool converged = false;
  bool settled = false;
  bool aligned = false;
  bool command_stable = false;
  bool gimbal_ready = false;
  bool already_fired = false;
  bool ready = false;
  bool fired = false;
  bool interval_blocked = false;
  int armor_id = -1;
  int nearest_armor_id = -1;
  int last_fired_armor_id = -1;
  double alignment_error_rad = 0;
  double alignment_tolerance_rad = 0;
  double z_error_m = 0;
  double center_age_s = 0;
  double predicted_hit_latency_s = 0;
  double command_yaw_delta_rad = 0;
  double command_pitch_delta_rad = 0;
  double gimbal_yaw_error_rad = 0;
  double gimbal_pitch_error_rad = 0;
  double since_last_fire_s = -1;
  double min_fire_interval_s = 0;
};

class Shooter
{
public:
  Shooter(const std::string & config_path);

  double judge_distance() const { return judge_distance_; }
  double first_tolerance() const { return first_tolerance_; }
  double second_tolerance() const { return second_tolerance_; }

  bool shoot(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos,
    bool observation_fresh = true);

  const PreciseFireDebug & debug() const { return precise_debug_; }

private:
  bool shoot_armor_aim(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos);
  bool shoot_precise(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos,
    std::chrono::steady_clock::time_point now, bool allow_fire);
  void reset_precise_fire();

  io::Command last_command_;
  bool has_last_command_ = false;
  double judge_distance_;
  double first_tolerance_;
  double second_tolerance_;
  bool auto_fire_;
  bool precise_fire_enabled_ = false;

  double precise_alignment_tolerance_ = 6.0 / 57.3;
  double precise_gimbal_tolerance_ = 2.0 / 57.3;
  double precise_command_tolerance_ = 1.0 / 57.3;
  double precise_vertical_tolerance_ = 0.06;
  double precise_fire_pulse_s_ = 0.004;
  double precise_settle_time_s_ = 0.15;
  double precise_min_fire_interval_s_ = 0.0;

  bool precise_has_target_ = false;
  bool precise_has_fired_ = false;
  ArmorName precise_target_name_ = ArmorName::not_armor;
  int precise_nearest_armor_id_ = -1;
  int precise_last_fired_armor_id_ = -1;
  std::chrono::steady_clock::time_point precise_fire_until_{};
  std::chrono::steady_clock::time_point precise_center_since_{};
  std::chrono::steady_clock::time_point precise_last_fire_time_{};
  bool precise_has_fire_time_ = false;
  PreciseFireDebug precise_debug_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP
