#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <atomic>
#include <chrono>
#include <list>
#include <optional>

#include "io/cboard.hpp"
#include "io/command.hpp"
#include "target.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid = false;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
};

struct AimDebug
{
  std::chrono::steady_clock::time_point image_time, base_time, prediction_time;
  double raw_bullet_speed = 0, used_bullet_speed = 0, delay_s = 0, fly_time_s = 0;
  // Command angles before yaw_offset_/pitch_offset_ were applied (radians).
  double pre_comp_yaw_rad = 0, pre_comp_pitch_rad = 0;
  bool speed_fallback = false, high_speed_branch = false;
  int status = 0;  // 0: no target, 1: no selected armor, 2: unsolvable trajectory, 3: valid
};

class Aimer
{
public:
  AimPoint debug_aim_point;
  AimDebug debug;
  explicit Aimer(const std::string & config_path);
  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now = true);

  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    io::ShootMode shoot_mode, bool to_now = true);

  // Radians internally, degrees at the live tuning boundary.
  void set_offsets_deg(double yaw_deg, double pitch_deg);
  double yaw_offset_deg() const;
  double pitch_offset_deg() const;

private:
  std::atomic<double> yaw_offset_{0.0};
  std::optional<double> left_yaw_offset_, right_yaw_offset_;
  std::atomic<double> pitch_offset_{0.0};
  double comming_angle_;
  double leaving_angle_;
  struct ArmorLock
  {
    ArmorName name;
    ArmorType type;
    int id;
  };
  std::optional<ArmorLock> lock_;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  AimPoint choose_aim_point(const Target & target, int & selected_id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
