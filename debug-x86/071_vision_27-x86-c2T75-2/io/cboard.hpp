#ifndef IO__CBOARD_HPP
#define IO__CBOARD_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <memory>
#include <map>
#include <mutex>
#include <thread>
#include <nlohmann/json.hpp>
#include <string>
#include <vector>
#include "io/command.hpp"
#include "io/damiao_usbcan.hpp"
#include "io/socketcan.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
enum Mode { idle, auto_aim, small_buff, big_buff, outpost };
const std::vector<std::string> MODES = {"idle", "auto_aim", "small_buff", "big_buff", "outpost"};
enum ShootMode { left_shoot, right_shoot, both_shoot };
const std::vector<std::string> SHOOT_MODES = {"left_shoot", "right_shoot", "both_shoot"};

class CBoard
{
public:
  std::atomic<double> bullet_speed{0}, ft_angle{0};
  std::atomic<Mode> mode{Mode::idle};
  std::atomic<ShootMode> shoot_mode{ShootMode::left_shoot};
  explicit CBoard(const std::string & config_path, bool telemetry_enabled = true);
  ~CBoard();
  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);
  void send(Command command) const;
  bool feedback_valid() const;
  nlohmann::json status() const;

private:
  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };
  tools::ThreadSafeQueue<IMUData, true> queue_{5000};
  IMUData data_ahead_{}, data_behind_{};
  bool have_pair_ = false;
  int quaternion_canid_ = 0, bullet_speed_canid_ = 0, send_canid_ = 0;
  int imu_timeout_ms_ = 100, feedback_timeout_ms_ = 100;
  bool tx_enabled_ = false;
  bool protocol_verified_ = false;
  bool require_status_feedback_ = true;
  int telemetry_port_ = 9870;
  std::atomic<uint64_t> rx_frames_{0}, rx_q_{0}, rx_status_{0}, invalid_frames_{0};
  std::atomic<double> yaw_{0}, pitch_{0}, roll_{0};
  mutable std::atomic<uint64_t> tx_submitted_{0}, tx_failed_{0}, tx_blocked_{0};
  mutable std::atomic<uint64_t> tx_attempted_{0};
  std::atomic<int> last_can_id_{-1};
  std::atomic<double> last_q_time_{0}, last_status_time_{0};
  void callback(const can_frame & frame);
  struct FrameStats { can_frame frame{}; uint64_t count = 0, previous = 0; double last = 0; };
  mutable std::mutex stats_mutex_;
  std::map<uint32_t, FrameStats> frames_;
  mutable can_frame last_tx_{};
  mutable double last_tx_time_ = 0;
  nlohmann::json snapshot_;
  std::atomic<bool> telemetry_quit_{false};
  void telemetry_loop();
  // Stop telemetry and transport workers before destroying the state above.
  // Stop callbacks before destroying the queue/counters.
  std::unique_ptr<SocketCAN> can_;
  std::unique_ptr<DamiaoUSBCAN> dm_can_;
  std::thread telemetry_thread_;
};
}  // namespace io
#endif
