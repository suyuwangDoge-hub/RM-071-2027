#include "tracker.hpp"
#include <cmath>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver, bool dt_gap_reset_enabled)
: solver_{solver},
  detect_count_(0),
  detect_miss_count_(0),
  tracking_miss_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  dt_gap_reset_enabled_(dt_gap_reset_enabled),
  omni_target_priority_{ArmorPriority::fifth}
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  if (min_detect_count_ < 1 || max_temp_lost_count_ < 0 || outpost_max_temp_lost_count_ < 0)
    throw std::invalid_argument("Tracker frame counts must be non-negative; min_detect_count >= 1");
  auto noise = [&](const char * key, double old_value) {
    const double value = yaml[key].as<double>(old_value);
    if (!std::isfinite(value) || value <= 0) throw std::invalid_argument(std::string(key) + " must be finite and positive");
    return value;
  };
  noise_.linear_accel_var = noise("ekf_linear_accel_var", 100);
  noise_.angular_accel_var = noise("ekf_angular_accel_var", 400);
  noise_.outpost_linear_accel_var = noise("ekf_outpost_linear_accel_var", 10);
  noise_.outpost_angular_accel_var = noise("ekf_outpost_angular_accel_var", 0.1);
  noise_.measure_yaw_pitch_var = noise("ekf_measure_yaw_pitch_var", 4e-3);
  noise_.measure_distance_base_var = noise("ekf_measure_distance_base_var", 1);
  noise_.measure_angle_base_var = noise("ekf_measure_angle_base_var", 9e-2);
  const auto p0 = yaml["ekf_p0_diag"];
  if (!p0) {
    p0_normal_ = Eigen::VectorXd{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1e-4, 1e-4}};
  } else {
    if (!p0.IsSequence() || p0.size() != 11)
      throw std::invalid_argument("ekf_p0_diag must contain 11 diagonal entries");
    p0_normal_.resize(11);
    for (int i = 0; i < 11; ++i) {
      const auto value = p0[i].as<double>();
      if (!std::isfinite(value) || value < 0)
        throw std::invalid_argument("ekf_p0_diag entries must be finite and non-negative");
      p0_normal_[i] = value;
    }
  }
  // C2T75-2：编号机器人固定几何，r=0.2 m、l=h=0。即使标定预设或旧配置把最后三项
  // P0 写成非零，运行时也强制为 0；目标状态中 r/l/h 的过程噪声 Q 始终为 0。
  p0_normal_.tail<3>().setZero();
  normal_temp_lost_count_ = max_temp_lost_count_;
}

std::string Tracker::state() const { return state_; }
std::optional<double> Tracker::last_dt_seconds() const { return last_dt_seconds_; }
const char * Tracker::observation_source() const { return observation_source_; }

bool Tracker::accept_timestamp(std::chrono::steady_clock::time_point t)
{
  last_dt_seconds_.reset();
  observation_source_ = "none";
  if (t == std::chrono::steady_clock::time_point{}) {
    tools::logger()->error("[Tracker] Missing host steady timestamp; frame rejected");
    return false;
  }
  if (has_last_timestamp_) {
    const double dt = tools::delta_time(t, last_timestamp_);
    if (!std::isfinite(dt) || dt < 0) {
      tools::logger()->error("[Tracker] Invalid host steady dt: {:.6f}s; frame rejected", dt);
      return false;
    }
    last_dt_seconds_ = dt;
    // --disable-dt-gap-reset completely bypasses the Large-dt guard (no warning,
    // no state reset), so a slow capture path can keep the true tracker dt.
    if (dt_gap_reset_enabled_ && state_ != "lost" && dt > 0.1) {
      tools::logger()->warn("[Tracker] Large dt: {:.3f}s", dt);
      state_ = "lost";
    }
  }
  last_timestamp_ = t;
  has_last_timestamp_ = true;
  return true;
}

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  if (!accept_timestamp(t)) return {};
  // 过滤掉非我方装甲板
  armors.remove_if([&](const auto_aim::Armor & a) { return a.color != enemy_color_; });

  // 过滤前哨站顶部装甲板
  // armors.remove_if([this](const auto_aim::Armor & a) {
  //   return a.name == ArmorName::outpost &&
  //          solver_.oupost_reprojection_error(a, 27.5 * CV_PI / 180.0) <
  //            solver_.oupost_reprojection_error(a, -15 * CV_PI / 180.0);
  // });

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort(
    [](const auto_aim::Armor & a, const auto_aim::Armor & b) { return a.priority < b.priority; });

  bool found;
  bool predicted = false;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    predicted = true;
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  observation_source_ =
    found ? "current_observation" : (predicted ? "prediction_only" : "historical_state");
  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  if (!accept_timestamp(t)) return {switch_target, {}};

  // 优先选择靠近图像中心的装甲板
  armors.sort([](const Armor & a, const Armor & b) {
    cv::Point2f img_center(1440 / 2, 1080 / 2);  // TODO
    auto distance_1 = cv::norm(a.center - img_center);
    auto distance_2 = cv::norm(b.center - img_center);
    return distance_1 < distance_2;
  });

  // 按优先级排序，优先级最高在首位(优先级越高数字越小，1的优先级最高)
  armors.sort([](const Armor & a, const Armor & b) { return a.priority < b.priority; });

  bool found;
  bool predicted = false;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    predicted = true;
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  observation_source_ =
    found ? "current_observation" : (predicted ? "prediction_only" : "historical_state");
  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    state_ = "detecting";
    detect_count_ = 1;
    detect_miss_count_ = 0;
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      detect_miss_count_ = 0;
      if (detect_count_ >= min_detect_count_) {
        state_ = "tracking";
        tracking_miss_count_ = 0;
      }
    } else {
      detect_count_ = 0;
      detect_miss_count_++;
      // 2026-12-29: 确认阶段容忍连续漏 1 帧，第 2 帧仍没匹配才回 lost。
      if (detect_miss_count_ >= 2) state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) {
      tracking_miss_count_ = 0;
      return;
    }
    // 2027-01-02：允许连续漏 2 帧，仍用预测状态保持 tracking；
    // 第 3 个连续漏检帧才进入 temp_lost。
    tracking_miss_count_++;
    if (tracking_miss_count_ <= 2) return;
    tracking_miss_count_ = 0;
    temp_lost_count_ = 1;
    state_ = "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
      detect_miss_count_ = 0;
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
      tracking_miss_count_ = 0;
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  solver_.solve(armor);

  // 根据兵种优化初始化参数
  // 2027 规则：所有编号机器人（哨兵/1~5 号）统一 4 块小装甲板；C2T75-2 固定几何
  // r=0.2 m、l=h=0，Tracker 构造器会强制把 r/l/h 的 P0 置零，不随标定预设改变。

  if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig, noise_);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig, noise_);
  }

  else {
    // 编号机器人：4 块小装甲板；固定 r=0.2 m、l=h=0，r/l/h 的 P0 已在构造器中强制为 0。
    target_ = Target(armor, t, 0.2, 4, p0_normal_, noise_);
  }

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.predict(t);

  int found_count = 0;
  double min_x = 1e10;  // 画面最左侧
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    found_count++;
    min_x = armor.center.x < min_x ? armor.center.x : min_x;
  }

  if (found_count == 0) return false;

  for (auto & armor : armors) {
    if (
      armor.name != target_.name || armor.type != target_.armor_type
      //  || armor.center.x != min_x
    )
      continue;

    solver_.solve(armor);

    target_.update(armor);
  }

  return true;
}

}  // namespace auto_aim
