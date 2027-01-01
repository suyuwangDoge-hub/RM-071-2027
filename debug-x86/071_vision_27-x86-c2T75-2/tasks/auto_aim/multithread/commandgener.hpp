#ifndef AUTO_AIM_MULTITHREAD__HPP
#define AUTO_AIM_MULTITHREAD__HPP

#include <optional>
#include <atomic>

#include "io/cboard.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/plotter.hpp"

namespace auto_aim
{
namespace multithread
{

class CommandGener
{
public:
  struct DebugSnapshot
  {
    AimPoint point;
    AimDebug aim;
    PreciseFireDebug fire;
    io::Command command;
    std::chrono::steady_clock::time_point generated_time;
    ArmorName target_name{};
    bool has_target = false;
    Eigen::Vector3d image_imu_ypr = Eigen::Vector3d::Zero();
  };
  CommandGener(
    auto_aim::Shooter & shooter, auto_aim::Aimer & aimer, io::CBoard * cboard,
    tools::Plotter & plotter, bool debug = false);

  ~CommandGener();

  void push(
    const std::list<auto_aim::Target> & targets, const std::chrono::steady_clock::time_point & t,
    double bullet_speed, const Eigen::Vector3d & gimbal_pos, bool allow_fire = true);
  std::optional<DebugSnapshot> latest_debug() const;

private:
  struct Input
  {
    std::list<auto_aim::Target> targets_;
    std::chrono::steady_clock::time_point t;
    // std::function<void()> decide;
    double bullet_speed;
    Eigen::Vector3d gimbal_pos;
    bool allow_fire = true;
  };

  io::CBoard * cboard_;
  auto_aim::Shooter & shooter_;
  auto_aim::Aimer & aimer_;
  tools::Plotter & plotter_;

  std::optional<Input> latest_;
  std::mutex mtx_;
  mutable std::mutex debug_mtx_;
  std::optional<DebugSnapshot> debug_snapshot_;
  std::condition_variable cv_;
  std::thread thread_;
  std::atomic<bool> stop_;
  bool debug_;

  void generate_command();
};

}  // namespace multithread

}  // namespace auto_aim

#endif  // AUTO_AIM_MULTITHREAD__HPP
