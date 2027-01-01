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

  // 目标约 0.5 转/秒；当前门槛 2.8274 rad/s ≈ 0.45 转/秒。
  auto_aim::Target half_rps(4.0, kPi, 0.2, 0.0);
  std::list<auto_aim::Target> half_rps_targets{half_rps};
  aimer.aim(half_rps_targets, timestamp, 23.0, false);
  require(aimer.debug.center_aim, "0.5 rev/s target should enter center aim");

  auto_aim::Target threshold_rps(4.0, 0.45 * 2 * kPi, 0.2, 0.0);
  std::list<auto_aim::Target> threshold_rps_targets{threshold_rps};
  aimer.aim(threshold_rps_targets, timestamp, 23.0, false);
  require(aimer.debug.center_aim, "0.45 rev/s target should enter center aim at the threshold");

  auto_aim::Target below_threshold_rps(4.0, 0.44 * 2 * kPi, 0.2, 0.0);
  std::list<auto_aim::Target> below_threshold_targets{below_threshold_rps};
  auto below_threshold_command = aimer.aim(below_threshold_targets, timestamp, 23.0, false);
  require(!aimer.debug.center_aim, "0.44 rev/s target is below the center-aim threshold");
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
    bool center_aim = true, bool fresh_observation = true)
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
    const bool fired = shooter.shoot(command, aimer, targets, gimbal, fresh_observation);
    command.shoot = fired;
    return fired;
  }

};

std::string replace_scalar_value(
  std::string text, const std::string & key, const std::string & value)
{
  const std::string marker = key + ":";
  std::size_t search = 0;
  while (true) {
    const auto position = text.find(marker, search);
    require(position != std::string::npos, "T75 config must contain the requested scalar");
    const auto line_feed = text.rfind('\n', position);
    const std::size_t line_start = line_feed == std::string::npos ? 0 : line_feed + 1;
    const std::string indent = text.substr(line_start, position - line_start);
    if (indent.find_first_not_of(" \t") == std::string::npos) {
      const std::size_t value_begin = position + marker.size();
      auto value_end = text.find_first_of("\r\n", value_begin);
      if (value_end == std::string::npos) value_end = text.size();
      return text.substr(0, line_start) + indent + marker + " " + value +
             text.substr(value_end);
    }
    search = position + marker.size();
  }
}

std::string make_test_config(
  const std::string & config_path, bool enabled, double min_fire_interval_s)
{
  std::ifstream input(config_path, std::ios::binary);
  require(input.good(), "cannot open T75 config");
  const std::string original((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
  std::string changed =
    replace_scalar_value(original, "auto_fire", enabled ? "true" : "false");
  changed = replace_scalar_value(
    changed, "min_fire_interval_s", std::to_string(min_fire_interval_s));
  const auto output_path =
    std::filesystem::temp_directory_path() /
    (std::string("c2t75_2_test_auto_fire_") + (enabled ? "1" : "0") + "_interval_" +
     std::to_string(static_cast<int>(min_fire_interval_s * 1000.0)) + ".yaml");
  std::ofstream output(output_path, std::ios::binary);
  output << changed;
  output.close();
  return output_path.string();
}

void test_shooter_without_firing(const std::string & config_path)
{
  const auto no_fire_config = make_test_config(config_path, false, 0.0);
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
  const auto auto_fire_config = make_test_config(config_path, true, 0.0);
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
  const auto auto_fire_config = make_test_config(config_path, true, 0.0);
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

void test_shooter_min_fire_interval(const std::string & config_path)
{
  constexpr double kMinIntervalS = 0.62;
  const auto interval_config = make_test_config(config_path, true, kMinIntervalS);
  ShooterSimulation simulation(interval_config);
  auto_aim::Shooter shooter(interval_config);

  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::milliseconds(2200);
  auto next = start;
  bool previous_fired = false;
  int shots = 0;
  int blocked_cycles = 0;
  std::chrono::steady_clock::time_point previous_shot{};

  while (next < deadline) {
    const auto now = std::chrono::steady_clock::now();
    const bool fired = simulation.step(shooter, now);
    require(
      std::abs(shooter.debug().min_fire_interval_s - kMinIntervalS) < 1e-9,
      "shooter debug must report the configured minimum fire interval");
    if (shooter.debug().interval_blocked) ++blocked_cycles;
    if (fired && !previous_fired) {
      if (shots > 0) {
        const double gap =
          std::chrono::duration<double>(now - previous_shot).count();
        require(gap >= kMinIntervalS - 0.001, "minimum fire interval was violated");
      }
      previous_shot = now;
      ++shots;
    }
    previous_fired = fired;
    next += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next);
  }

  std::error_code ignored;
  std::filesystem::remove(interval_config, ignored);

  require(shots >= 2, "a long enough run should fire again after the minimum interval");
  require(blocked_cycles > 0, "minimum fire interval should block an early alignment");
}

void test_shooter_gimbal_gate_uses_yaw_only(const std::string & config_path)
{
  const auto test_config = make_test_config(config_path, true, 0.0);
  constexpr double tolerance_rad = 2.2 / 57.3;

  // pitch 明显超限、yaw 正常：只判断 yaw 后应能够触发。
  {
    ShooterSimulation simulation(test_config);
    simulation.gimbal[1] = 0.20;
    auto_aim::Shooter shooter(test_config);
    const auto start = std::chrono::steady_clock::now();
    auto next = start;
    int shots = 0;
    bool previous_fired = false;
    while (next < start + std::chrono::milliseconds(900)) {
      const auto now = std::chrono::steady_clock::now();
      const bool fired = simulation.step(shooter, now);
      // 触发后的 5 ms 脉冲保持帧会走 already_fired 快速返回，门限只在脉冲首帧检查。
      if (fired && !previous_fired) {
        ++shots;
        require(shooter.debug().gimbal_ready, "yaw-valid cycle should report gimbal_ready");
        require(
          std::abs(shooter.debug().gimbal_pitch_error_rad) > tolerance_rad,
          "pitch error must still be recorded even though it no longer blocks firing");
      }
      previous_fired = fired;
      next += std::chrono::milliseconds(2);
      std::this_thread::sleep_until(next);
    }
    require(shots > 0, "pitch error alone must not block a precision fire trigger");
  }

  // yaw 超限、pitch 正常：必须继续阻断，确认只放开 pitch 而不是取消整个云台门限。
  {
    ShooterSimulation simulation(test_config);
    simulation.gimbal[0] = 0.20;
    auto_aim::Shooter shooter(test_config);
    const auto start = std::chrono::steady_clock::now();
    auto next = start;
    while (next < start + std::chrono::milliseconds(900)) {
      const auto now = std::chrono::steady_clock::now();
      require(!simulation.step(shooter, now), "yaw error must still block precision fire");
      require(!shooter.debug().gimbal_ready, "yaw error must keep gimbal_ready false");
      next += std::chrono::milliseconds(2);
      std::this_thread::sleep_until(next);
    }
  }

  std::error_code ignored;
  std::filesystem::remove(test_config, ignored);
}

void test_shooter_stale_observation_blocks_fire(const std::string & config_path)
{
  const auto test_config = make_test_config(config_path, true, 0.0);
  ShooterSimulation simulation(test_config);
  auto_aim::Shooter shooter(test_config);

  const auto start = std::chrono::steady_clock::now();
  auto next = start;
  int ready_cycles = 0;
  while (next < start + std::chrono::milliseconds(900)) {
    const auto now = std::chrono::steady_clock::now();
    require(
      !simulation.step(shooter, now, true, false),
      "stale prediction_only observation must not trigger a shot");
    if (shooter.debug().ready) ++ready_cycles;
    next += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next);
  }
  require(ready_cycles > 0, "stale observation should still compute aim/fire readiness");

  bool fired_fresh = false;
  next = std::chrono::steady_clock::now();
  while (next < start + std::chrono::milliseconds(1800) && !fired_fresh) {
    const auto now = std::chrono::steady_clock::now();
    fired_fresh = simulation.step(shooter, now, true, true);
    next += std::chrono::milliseconds(2);
    std::this_thread::sleep_until(next);
  }
  require(fired_fresh, "a fresh observation must allow the precision trigger again");

  std::error_code ignored;
  std::filesystem::remove(test_config, ignored);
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
    test_shooter_min_fire_interval(argv[1]);
    test_shooter_gimbal_gate_uses_yaw_only(argv[1]);
    test_shooter_stale_observation_blocks_fire(argv[1]);
  } catch (const std::exception & error) {
    std::cerr << "precise_aim_test failed: " << error.what() << '\n';
    return 1;
  }
  std::cout << "precise_aim_test passed\n";
  return 0;
}
