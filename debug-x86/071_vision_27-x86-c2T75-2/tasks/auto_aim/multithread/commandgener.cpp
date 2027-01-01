#include "commandgener.hpp"

#include <cmath>

#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace multithread
{

CommandGener::CommandGener(
  auto_aim::Shooter & shooter, auto_aim::Aimer & aimer, io::CBoard * cboard,
  tools::Plotter & plotter, bool debug)
: shooter_(shooter), aimer_(aimer), cboard_(cboard), plotter_(plotter), stop_(false), debug_(debug)
{
  thread_ = std::thread(&CommandGener::generate_command, this);
}

CommandGener::~CommandGener()
{
  stop_ = true;
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

std::optional<CommandGener::DebugSnapshot> CommandGener::latest_debug() const
{
  std::lock_guard<std::mutex> lock(debug_mtx_);
  return debug_snapshot_;
}

void CommandGener::push(
  const std::list<auto_aim::Target> & targets, const std::chrono::steady_clock::time_point & t,
  double bullet_speed, const Eigen::Vector3d & gimbal_pos, bool allow_fire)
{
  std::lock_guard<std::mutex> lock(mtx_);
  latest_ = {targets, t, bullet_speed, gimbal_pos, allow_fire};
  cv_.notify_one();
}

void CommandGener::generate_command()
{
  auto t0 = std::chrono::steady_clock::now();
  auto last_plot = t0;
  while (!stop_) {
    std::optional<Input> input;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (latest_ && tools::delta_time(std::chrono::steady_clock::now(), latest_->t) < 0.2) {
        input = latest_;
      } else
        input = std::nullopt;
    }
    if (input) {
      auto command = aimer_.aim(input->targets_, input->t, input->bullet_speed);
      command.shoot = shooter_.shoot(
        command, aimer_, input->targets_, input->gimbal_pos, input->allow_fire);
      command.horizon_distance = input->targets_.empty()
                                   ? 0
                                   : std::sqrt(
                                       tools::square(input->targets_.front().ekf_x()[0]) +
                                       tools::square(input->targets_.front().ekf_x()[2]));
      if (cboard_) cboard_->send(command);
      if (debug_) {
        DebugSnapshot snapshot;
        snapshot.point = aimer_.debug_aim_point;
        snapshot.aim = aimer_.debug;
        snapshot.fire = shooter_.debug();
        snapshot.command = command;
        snapshot.generated_time = std::chrono::steady_clock::now();
        snapshot.has_target = !input->targets_.empty();
        if (snapshot.has_target) snapshot.target_name = input->targets_.front().name;
        snapshot.image_imu_ypr = input->gimbal_pos;
        std::lock_guard<std::mutex> lock(debug_mtx_);
        debug_snapshot_ = snapshot;
      }
      if (debug_ && tools::delta_time(std::chrono::steady_clock::now(), last_plot) >= 0.02) {
        last_plot = std::chrono::steady_clock::now();
        nlohmann::json data;
        data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);
        data["cmd_yaw"] = command.yaw * 57.3;
        data["cmd_pitch"] = command.pitch * 57.3;
        data["shoot"] = command.shoot;
        data["horizon_distance"] = command.horizon_distance;
        auto & d = data["debug"];
        d["aim_status"] = aimer_.debug.status;
        d["command_valid"] = command.control;
        d["image_age_s"] = tools::delta_time(last_plot, input->t);
        d["delay_s"] = aimer_.debug.delay_s;
        d["high_speed_branch"] = aimer_.debug.high_speed_branch;
        d["fly_time_s"] = aimer_.debug.fly_time_s;
        d["raw_bullet_speed_mps"] = input->bullet_speed;
        d["raw_bullet_speed_valid"] = std::isfinite(input->bullet_speed);
        d["used_bullet_speed_mps"] = aimer_.debug.used_bullet_speed;
        d["speed_fallback"] = aimer_.debug.speed_fallback;
        d["shoot_requested"] = command.shoot;
        d["center_aim"] = aimer_.debug.center_aim;
        const auto & precise = shooter_.debug();
        d["precise_armor_id"] = precise.armor_id;
        d["precise_nearest_armor_id"] = precise.nearest_armor_id;
        d["precise_last_fired_armor_id"] = precise.last_fired_armor_id;
        d["precise_converged"] = precise.converged;
        d["precise_settled"] = precise.settled;
        d["precise_aligned"] = precise.aligned;
        d["precise_already_fired"] = precise.already_fired;
        d["precise_ready"] = precise.ready;
        d["precise_command_stable"] = precise.command_stable;
        d["precise_gimbal_ready"] = precise.gimbal_ready;
        d["precise_fired_this_cycle"] = precise.fired;
        d["precise_interval_blocked"] = precise.interval_blocked;
        d["precise_min_fire_interval_s"] = precise.min_fire_interval_s;
        d["precise_since_last_fire_s"] = precise.since_last_fire_s;
        d["precise_alignment_error_deg"] = precise.alignment_error_rad * 57.3;
        d["precise_alignment_tolerance_deg"] = precise.alignment_tolerance_rad * 57.3;
        d["precise_z_error_m"] = precise.z_error_m;
        d["precise_center_age_s"] = precise.center_age_s;
        d["precise_predicted_hit_latency_s"] = precise.predicted_hit_latency_s;
        d["precise_command_yaw_delta_deg"] = precise.command_yaw_delta_rad * 57.3;
        d["precise_command_pitch_delta_deg"] = precise.command_pitch_delta_rad * 57.3;
        d["precise_gimbal_yaw_error_deg"] = precise.gimbal_yaw_error_rad * 57.3;
        d["precise_gimbal_pitch_error_deg"] = precise.gimbal_pitch_error_rad * 57.3;
        d["cmd_yaw_rad"] = command.yaw;
        d["cmd_pitch_rad"] = command.pitch;
        d["yaw_offset_deg"] = aimer_.yaw_offset_deg();
        d["pitch_offset_deg"] = aimer_.pitch_offset_deg();
        d["horizon_distance_m"] = command.horizon_distance;
        d["image_imu_yaw_rad"] = input->gimbal_pos[0];
        d["image_imu_pitch_rad"] = input->gimbal_pos[1];
        d["feedback_valid"] = cboard_ && cboard_->feedback_valid();
        if (command.control) {
          const auto & selected = aimer_.debug_aim_point.xyza;
          const double aim_azimuth = std::atan2(selected.y(), selected.x());
          const double aim_line_pitch = std::atan2(selected.z(), std::hypot(selected.x(), selected.y()));
          d["prediction_from_image_s"] = tools::delta_time(aimer_.debug.prediction_time, input->t);
          d["base_prediction_from_image_s"] = tools::delta_time(aimer_.debug.base_time, input->t);
          d["selected_armor_x_m"] = selected.x();
          d["selected_armor_y_m"] = selected.y();
          d["selected_armor_z_m"] = selected.z();
          d["selected_armor_rotation_rad"] = selected.w();
          d["aim_point_x_m"] = selected.x();
          d["aim_point_y_m"] = selected.y();
          d["aim_point_z_m"] = selected.z();
          d["aim_azimuth_rad"] = aim_azimuth;
          d["aim_line_pitch_rad"] = aim_line_pitch;
          d["pre_comp_yaw_rad"] = aimer_.debug.pre_comp_yaw_rad;
          d["pre_comp_pitch_rad"] = aimer_.debug.pre_comp_pitch_rad;
          d["cmd_minus_aim_azimuth_rad"] = tools::limit_rad(command.yaw - aim_azimuth);
          d["cmd_minus_aim_line_pitch_rad"] = command.pitch - aim_line_pitch;
          d["cmd_minus_image_imu_yaw_rad"] = tools::limit_rad(command.yaw - input->gimbal_pos[0]);
          d["cmd_minus_image_imu_pitch_rad"] = command.pitch - input->gimbal_pos[1];
        }
        if (!input->targets_.empty()) {
          const auto & x = input->targets_.front().ekf_x();
          d["target_state_age_s"] = tools::delta_time(last_plot, input->targets_.front().timestamp());
          d["target_center_x_m"] = x[0]; d["target_vx_mps"] = x[1];
          d["target_center_y_m"] = x[2]; d["target_vy_mps"] = x[3];
          d["target_center_z_m"] = x[4]; d["target_vz_mps"] = x[5];
          d["target_rotation_rad"] = x[6]; d["target_rotation_speed_radps"] = x[7];
        }
        plotter_.plot(data);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));  //approximately 500Hz
  }
}

}  // namespace multithread

}  // namespace auto_aim
