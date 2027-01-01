#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <list>
#include <stdexcept>
#include <string>
#include <thread>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/target.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;

void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

void test_aimer_center_mode(const std::string & config_path)
{
  auto_aim::Aimer aimer(config_path);
  const auto timestamp = std::chrono::steady_clock::now();

  auto_aim::Target fast(4.0, 10.0, 0.2, 0.0);
  std::list<auto_aim::Target> fast_targets{fast};
  auto fast_command = aimer.aim(fast_targets, timestamp, 23.0, false);
  require(fast_command.control, "high-speed target should produce a command");
  require(aimer.debug.center_aim, "high-speed four-armor target should use center aim");
  require(aimer.debug_aim_point.valid, "center aim point should be valid");
  require(
    std::abs(aimer.debug_aim_point.xyza.x() - 4.0) < 1e-6 &&
      std::abs(aimer.debug_aim_point.xyza.y()) < 1e-6,
    "center aim must stay on the chassis center, not an armor offset");

  // 目标约 0.5 转/秒；当前门槛 2.30 rad/s ≈ 0.366 转/秒。
  auto_aim::Target half_rps(4.0, kPi, 0.2, 0.0);
  std::list<auto_aim::Target> half_rps_targets{half_rps};
  aimer.aim(half_rps_targets, timestamp, 23.0, false);
  require(aimer.debug.center_aim, "0.5 rev/s target should enter center aim");

  auto_aim::Target threshold_rps(4.0, 0.39 * 2 * kPi, 0.2, 0.0);
  std::list<auto_aim::Target> threshold_rps_targets{threshold_rps};
  aimer.aim(threshold_rps_targets, timestamp, 23.0, false);
  require(aimer.debug.center_aim, "0.39 rev/s target should enter center aim at the threshold");

  auto_aim::Target below_threshold_rps(4.0, 0.36 * 2 * kPi, 0.2, 0.0);
  std::list<auto_aim::Target> below_threshold_targets{below_threshold_rps};
  auto below_threshold_command = aimer.aim(below_threshold_targets, timestamp, 23.0, false);
  require(!aimer.debug.center_aim, "0.36 rev/s target is below the center-aim threshold");
  require(
    !below_threshold_command.control && !below_threshold_command.shoot,
    "below-threshold target must hold instead of falling back to armor aim");
  require(
    !aimer.debug_aim_point.valid,
    "hold must not produce an armor aim point");

  auto_aim::Target slow(4.0, 1.0, 0.2, 0.0);
  std::list<auto_aim::Target> slow_targets{slow};
  auto slow_command = aimer.aim(slow_targets, timestamp, 23.0, false);
  require(!aimer.debug.center_aim, "low-speed target must not enter center aim");
  require(
    !slow_command.control && !slow_command.shoot,
    "low-speed target must hold without firing");
  require(!aimer.debug_aim_point.valid, "low-speed hold must not aim at an armor");
}

// 用真实 Target + Shooter 做无硬件回归：目标中心在原点前方 4 m，以 10 rad/s 旋转。
// Aimer 的公开调试量在这里手动填成瞄准解，验证 Shooter 的未来时刻判定与资格状态机；
// 非中心模式专项用例再验证精准开启时不得走旧装甲分支。
struct ShooterSimulation
{
  auto_aim::Target simulated;
  auto_aim::Aimer aimer;
  io::Command command{true, false, 0.0, 0.0, 0.0};
  Eigen::Vector3d gimbal = Eigen::Vector3d::Zero();

  explicit ShooterSimulation(const std::string & config_path)
  : simulated(4.0, 10.0, 0.2, 0.0), aimer(config_path)
  {
  }

  bool step(
    auto_aim::Shooter & shooter, std::chrono::steady_clock::time_point now,
    bool center_aim = true)
  {
    simulated.predict(now);

    aimer.debug = {};
    aimer.debug.image_time = now;
    aimer.debug.base_time = now + std::chrono::milliseconds(15);
    aimer.debug.prediction_time = now + std::chrono::milliseconds(189);
    aimer.debug.status = 3;
    aimer.debug.center_aim = center_aim;
    aimer.debug_aim_point.valid = true;
    aimer.debug_aim_point.xyza = Eigen::Vector4d{4.0, 0.0, 0.0, 0.0};

    std::list<auto_aim::Target> targets{simulated};
    const bool fired = shooter.shoot(command, aimer, targets, gimbal);
    command.shoot = fired;
    return fired;
  }

};

std::string make_auto_fire_config(const std::string & config_path, bool enabled)
{
  std::ifstream input(config_path, std::ios::binary);
  require(input.good(), "cannot open T75 config");
  const std::string original((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  const std::string from = enabled ? "auto_fire: false" : "auto_fire: true";
  const std::string to = enabled ? "auto_fire: true " : "auto_fire: false ";
  std::string needle = from;
  auto position = original.find(needle);
  if (position == std::string::npos) {
    needle = to;
    position = original.find(needle);
  }
  require(position != std::string::npos, "T75 config must contain auto_fire");
  std::string changed = original;
  changed.replace(position, needle.size(), to);
  const auto output_path =
    std::filesystem::temp_directory_path() /
    (enabled ? "c2t75_2_precise_fire_true.yaml" : "c2t75_2_precise_fire_false.yaml");
  std::ofstream output(output_path, std::ios::binary);
  output << changed;
  output.close();
  return output_path.string();
}

void test_shooter_without_firing(const std::string & config_path)
{
  const auto no_fire_config = make_auto_fire_config(config_path, false);
  ShooterSimulation simulation(no_fire_config);
  auto_aim::Shooter shooter(no_fire_config);
  require(!shooter.debug().center_aim, "debug must be empty before the first cycle");

  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::milliseconds(1200);
  auto next = start;
  int ready_cycles = 0;
  bool saw_blocked_after_fire = false;
  while (next < deadline) {
    const auto now = std::chrono::steady_clock::now();
    const bool fired = simulation.step(shooter, now);
    require(!fired, "auto_fire=false must never return shoot=true");
    require(!simulation.command.shoot, "auto_fire=false must never set command.shoot");
    if (shooter.debug().ready) ++ready_cycles;
    if (shooter.debug().already_fired) saw_blocked_after_fire = true;
    next += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next);
  }

  require(ready_cycles > 0, "alignment window should produce precise_ready with auto_fire=false");
  require(!saw_blocked_after_fire, "no plate may be latched while firing is disabled");
  std::error_code ignored;
  std::filesystem::remove(no_fire_config, ignored);
}

void test_shooter_one_trigger_per_plate(const std::string & config_path)
{
  const auto auto_fire_config = make_auto_fire_config(config_path, true);
  ShooterSimulation simulation(auto_fire_config);
  auto_aim::Shooter shooter(auto_fire_config);

  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::milliseconds(1400);
  auto next = start;
  int shots = 0;
  int pulse_cycles = 0;
  int max_pulse_cycles = 0;
  int blocked_cycles = 0;
  int previous_armor = -1;
  bool previous_fired = false;
  std::chrono::steady_clock::time_point pulse_started_at{};
  double max_pulse_duration_s = 0.0;

  while (next < deadline) {
    const auto now = std::chrono::steady_clock::now();
    const bool fired = simulation.step(shooter, now);
    if (fired) {
      ++pulse_cycles;
      if (!previous_fired) pulse_started_at = now;
      max_pulse_duration_s =
        std::max(max_pulse_duration_s, std::chrono::duration<double>(now - pulse_started_at).count());
      if (!previous_fired) {
        ++shots;
        const int armor = shooter.debug().armor_id;
        require(shooter.debug().ready, "firing cycle must have all gates ready");
        require(armor >= 0 && armor < 4, "firing cycle must identify a valid armor");
        require(previous_armor != armor, "the same armor must not trigger twice in a row");
        previous_armor = armor;
      }
    } else {
      max_pulse_cycles = std::max(max_pulse_cycles, pulse_cycles);
      pulse_cycles = 0;
      if (shooter.debug().already_fired) ++blocked_cycles;
    }
    previous_fired = fired;
    next += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next);
  }
  max_pulse_cycles = std::max(max_pulse_cycles, pulse_cycles);

  std::error_code ignored;
  std::filesystem::remove(auto_fire_config, ignored);

  require(shots >= 4, "a 10 rad/s target should get one trigger per plate over 1.4 s");
  require(blocked_cycles > 0, "already-fired latch should be observable");
  require(max_pulse_cycles >= 1, "fire pulse should span at least one command cycle");
  // 产品逻辑用配置的时间窗（当前5 ms），不依赖循环次数；留出调度抖动余量。
  require(max_pulse_duration_s <= 0.03, "fire pulse duration out of expected range");
}

void test_shooter_no_armor_fallback(const std::string & config_path)
{
  const auto auto_fire_config = make_auto_fire_config(config_path, true);
  ShooterSimulation simulation(auto_fire_config);
  auto_aim::Shooter shooter(auto_fire_config);

  const auto start = std::chrono::steady_clock::now();
  auto next = start;
  for (int i = 0; i < 20; ++i) {
    const auto now = std::chrono::steady_clock::now();
    require(
      !simulation.step(shooter, now, false),
      "precise mode must not fire through the legacy armor fallback");
    require(!simulation.command.shoot, "fallback hold must keep command.shoot false");
    next += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next);
  }

  std::error_code ignored;
  std::filesystem::remove(auto_fire_config, ignored);
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: precise_aim_test <standard4_T75.yaml>\n";
    return 2;
  }
  try {
    test_aimer_center_mode(argv[1]);
    test_shooter_without_firing(argv[1]);
    test_shooter_no_armor_fallback(argv[1]);
    test_shooter_one_trigger_per_plate(argv[1]);
  } catch (const std::exception & error) {
    std::cerr << "precise_aim_test failed: " << error.what() << '\n';
    return 1;
  }
  std::cout << "precise_aim_test passed\n";
  return 0;
}
