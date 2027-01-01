#include "cboard.hpp"
#include <algorithm>
#include <cmath>
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"
#include "tools/plotter.hpp"

namespace io
{
namespace
{
double monotonic_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
int16_t read_be16(const uint8_t * bytes)
{
  const int value = int(bytes[0]) * 256 + bytes[1];
  return static_cast<int16_t>(value >= 32768 ? value - 65536 : value);
}
}

CBoard::CBoard(const std::string & config_path, bool telemetry_enabled)
{
  auto yaml = tools::load(config_path);
  quaternion_canid_ = tools::read<int>(yaml, "quaternion_canid");
  bullet_speed_canid_ = tools::read<int>(yaml, "bullet_speed_canid");
  send_canid_ = tools::read<int>(yaml, "send_canid");
  for (int id : {quaternion_canid_, bullet_speed_canid_, send_canid_})
    if (id < 0 || id > CAN_SFF_MASK) throw std::invalid_argument("CBoard requires standard CAN IDs");
  imu_timeout_ms_ = yaml["imu_timeout_ms"].as<int>(100);
  feedback_timeout_ms_ = yaml["feedback_timeout_ms"].as<int>(100);
  require_status_feedback_ = yaml["require_status_feedback"].as<bool>(true);
  if (imu_timeout_ms_ <= 0 || feedback_timeout_ms_ <= 0)
    throw std::invalid_argument("CAN timeouts must be positive");
  auto backend = yaml["can_backend"].as<std::string>("socketcan");
  protocol_verified_ = yaml["can_protocol_verified"].as<bool>(backend == "socketcan");
  telemetry_port_ = yaml["can_telemetry_port"].as<int>(9870);
  if (telemetry_port_ < 1 || telemetry_port_ > 65535)
    throw std::invalid_argument("can_telemetry_port must be 1..65535");
  // Existing configs retain SocketCAN; a new DM setup defaults to receive-only.
  tx_enabled_ = yaml["can_tx_enabled"].as<bool>(backend == "socketcan");
  auto callback = [this](const can_frame & frame) { this->callback(frame); };
  if (backend == "socketcan") {
    can_ = std::make_unique<SocketCAN>(tools::read<std::string>(yaml, "can_interface"), callback);
  } else if (backend == "damiao_usb") {
    dm_can_ = std::make_unique<DamiaoUSBCAN>(
      tools::read<std::string>(yaml, "damiao_port"), yaml["damiao_serial_baud"].as<int>(921600),
      yaml["damiao_can_bitrate"].as<int>(0), callback);
  } else {
    throw std::invalid_argument("Unknown can_backend: " + backend);
  }
  tools::logger()->info(
    "[CBoard] backend={}, CAN TX enabled={}, internal telemetry={}; waiting for valid feedback",
    backend, tx_enabled_, telemetry_enabled);
  if (telemetry_enabled)
    telemetry_thread_ = std::thread(&CBoard::telemetry_loop, this);
}

CBoard::~CBoard()
{
  telemetry_quit_ = true;
  if (telemetry_thread_.joinable()) telemetry_thread_.join();
  dm_can_.reset();
  can_.reset();
}

Eigen::Quaterniond CBoard::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(imu_timeout_ms_);
  auto next = [&](IMUData & value) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - std::chrono::steady_clock::now());
    if (remaining.count() < 0 || !queue_.pop_for(value, remaining)) {
      have_pair_ = false;
      throw std::runtime_error("CAN IMU timeout: no valid quaternion covering the camera timestamp");
    }
  };
  if (!have_pair_) {
    next(data_ahead_);
    next(data_behind_);
    have_pair_ = true;
  }
  while (data_behind_.timestamp < timestamp) {
    data_ahead_ = data_behind_;
    next(data_behind_);
  }
  if (timestamp < data_ahead_.timestamp)
    throw std::runtime_error("Camera timestamp precedes available CAN IMU samples");
  const auto dt = tools::delta_time(data_behind_.timestamp, data_ahead_.timestamp);
  if (dt <= 0) throw std::runtime_error("Non-increasing CAN IMU timestamps");
  return data_ahead_.q.slerp(
    tools::delta_time(timestamp, data_ahead_.timestamp) / dt, data_behind_.q).normalized();
}

bool CBoard::feedback_valid() const
{
  const auto now = monotonic_seconds();
  if (!protocol_verified_ || rx_q_ == 0) return false;
  if ((now - last_q_time_) * 1000 >= feedback_timeout_ms_) return false;
  // Some C boards only publish the quaternion (0x100); when configured to
  // tolerate that, use quaternion-only feedback so the IMU and TX gate still
  // work. The default remains the original quaternion + status requirement.
  return !require_status_feedback_ ||
         (rx_status_ > 0 && (now - last_status_time_) * 1000 < feedback_timeout_ms_);
}

void CBoard::send(Command command) const
{
  ++tx_attempted_;
  if (!tx_enabled_ || !feedback_valid()) {
    ++tx_blocked_;
    return;
  }
  can_frame frame{};
  frame.can_id = send_canid_;
  frame.can_dlc = 8;
  frame.data[0] = command.control;
  frame.data[1] = command.shoot;
  const double angles[] = {command.yaw, command.pitch};
  for (int i = 0; i < 2; ++i) {
    const auto scaled = angles[i] * 1e4;
    if (!std::isfinite(scaled) || scaled < -32768 || scaled > 32767) {
      ++tx_failed_;
      return;
    }
    const auto bits = static_cast<uint16_t>(static_cast<int16_t>(scaled));
    frame.data[2 + 2 * i] = bits >> 8;
    frame.data[3 + 2 * i] = bits;
  }

  // This legacy field is only used by UAVs. Do not drop the whole yaw/pitch
  // command when a ground target is farther than the int16 Q4 range (3.2767 m).
  auto distance_scaled = command.horizon_distance * 1e4;
  if (!std::isfinite(distance_scaled)) distance_scaled = 0;
  distance_scaled = std::clamp(distance_scaled, -32768.0, 32767.0);
  const auto distance_bits =
    static_cast<uint16_t>(static_cast<int16_t>(distance_scaled));
  frame.data[6] = distance_bits >> 8;
  frame.data[7] = distance_bits;
  try {
    if (dm_can_) dm_can_->write(frame);
    else can_->write(&frame);
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++tx_submitted_;  // Host write only; not proof of MCU reception.
    last_tx_ = frame;
    last_tx_time_ = monotonic_seconds();
  } catch (const std::exception & e) {
    ++tx_failed_;
    if (tx_failed_.load() == 1) tools::logger()->warn("[CBoard] TX failed: {}", e.what());
  }
}

void CBoard::callback(const can_frame & frame)
{
  if (frame.can_dlc > 8 || (frame.can_id & CAN_ERR_FLAG)) { ++invalid_frames_; return; }
  last_can_id_ = frame.can_id & CAN_EFF_MASK;
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++rx_frames_;
    auto & stats = frames_[frame.can_id];
    stats.frame = frame;
    ++stats.count;
    stats.last = monotonic_seconds();
  }
  if (rx_frames_ <= 8) {
    std::string hex;
    for (int i = 0; i < std::min<int>(frame.can_dlc, 8); ++i)
      hex += fmt::format("{:02X} ", frame.data[i]);
    tools::logger()->info("[CBoard] RX id={:#x} dlc={} data={}", frame.can_id, frame.can_dlc, hex);
  }
  if (!protocol_verified_) return;
  if (frame.can_id != static_cast<unsigned>(quaternion_canid_) &&
      frame.can_id != static_cast<unsigned>(bullet_speed_canid_)) return;
  const auto expected_dlc = frame.can_id == static_cast<unsigned>(quaternion_canid_) ? 8 : 6;
  if (frame.can_dlc != expected_dlc) { ++invalid_frames_; return; }
  const auto timestamp = std::chrono::steady_clock::now();
  if (frame.can_id == static_cast<unsigned>(quaternion_canid_)) {
    const auto x = read_be16(frame.data) / 1e4;
    const auto y = read_be16(frame.data + 2) / 1e4;
    const auto z = read_be16(frame.data + 4) / 1e4;
    const auto w = read_be16(frame.data + 6) / 1e4;
    if (std::abs(x * x + y * y + z * z + w * w - 1) > 1e-2) {
      ++invalid_frames_; return;
    }
    const Eigen::Quaterniond q(w, x, y, z);
    const auto normalized_q = q.normalized();
    queue_.push({normalized_q, timestamp});
    const auto ypr = tools::eulers(normalized_q, 2, 1, 0);
    yaw_ = ypr[0];
    pitch_ = ypr[1];
    roll_ = ypr[2];
    last_q_time_ = monotonic_seconds();
    ++rx_q_;
  } else {
    const auto speed = read_be16(frame.data) / 1e2;
    if (frame.data[2] >= MODES.size() || frame.data[3] >= SHOOT_MODES.size() || speed < 0) {
      ++invalid_frames_; return;
    }
    bullet_speed = speed;
    mode = Mode(frame.data[2]);
    shoot_mode = ShootMode(frame.data[3]);
    ft_angle = read_be16(frame.data + 4) / 1e4;
    last_status_time_ = monotonic_seconds();
    ++rx_status_;
  }
}

nlohmann::json CBoard::status() const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  return snapshot_;
}

void CBoard::telemetry_loop()
{
  tools::Plotter plotter("127.0.0.1", telemetry_port_, "influx", "project");
  const auto start = monotonic_seconds();
  auto previous_time = start;
  uint64_t previous_rx = 0, previous_tx = 0;
  auto next = std::chrono::steady_clock::now();
  const auto raw_fields = [](const can_frame & frame) {
    nlohmann::json row = {
      {"can_id", frame.can_id & CAN_EFF_MASK},
      {"extended", int(bool(frame.can_id & CAN_EFF_FLAG))},
      {"rtr", int(bool(frame.can_id & CAN_RTR_FLAG))}, {"dlc", frame.can_dlc}};
    for (int i = 0; i < 8; ++i)
      row["data" + std::to_string(i)] = i < frame.can_dlc && !(frame.can_id & CAN_RTR_FLAG)
        ? nlohmann::json(frame.data[i]) : nlohmann::json(nullptr);
    return row;
  };
  while (!telemetry_quit_) {
    next += std::chrono::milliseconds(100);
    std::this_thread::sleep_until(next);
    if (telemetry_quit_) break;
    const auto now = monotonic_seconds();
    const auto elapsed = now - start;
    const auto window = now - previous_time;
    uint64_t rx = 0, tx = 0;
    nlohmann::json data = {
      {"elapsed_s", elapsed},
      {"comm", {
        {"tx_attempted", tx_attempted_.load()},
        {"tx_failed", tx_failed_.load()}, {"tx_blocked", tx_blocked_.load()},
        {"tx_enabled", int(tx_enabled_)}, {"invalid_frames", invalid_frames_.load()},
        {"udp_errors", plotter.errors()}}},
      {"feedback", {{"protocol_verified", int(protocol_verified_)},
        {"valid", int(feedback_valid())}, {"yaw", nullptr}, {"pitch", nullptr},
        {"roll", nullptr}, {"mode", nullptr}, {"shoot_mode", nullptr},
        {"bullet_speed", nullptr}, {"ft_angle", nullptr}}},
      {"tx", {{"valid", 0}}},
      {"can", nlohmann::json::object()}};
    if (protocol_verified_ && feedback_valid()) {
      data["feedback"]["yaw"] = yaw_.load();
      data["feedback"]["pitch"] = pitch_.load();
      data["feedback"]["roll"] = roll_.load();
      data["feedback"]["mode"] = int(mode.load());
      data["feedback"]["shoot_mode"] = int(shoot_mode.load());
      data["feedback"]["bullet_speed"] = bullet_speed.load();
      data["feedback"]["ft_angle"] = ft_angle.load();
    }
    if (dm_can_) {
      data["comm"]["connected"] = int(dm_can_->connected.load());
      data["comm"]["rx_bytes"] = dm_can_->rx_bytes.load();
      data["comm"]["discarded_bytes"] = dm_can_->discarded_bytes.load();
      data["comm"]["adapter_tx_acks"] = dm_can_->tx_acks.load();
      data["comm"]["adapter_errors"] = dm_can_->adapter_errors.load();
    }
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      rx = rx_frames_.load(); tx = tx_submitted_.load();
      data["comm"]["rx_frames"] = rx;
      data["comm"]["tx_submitted"] = tx;
      data["comm"]["rx_rate_hz"] = (rx-previous_rx)/window;
      data["comm"]["tx_rate_hz"] = (tx-previous_tx)/window;
      data["comm"]["rx_average_hz"] = rx/elapsed;
      data["comm"]["tx_average_hz"] = tx/elapsed;
      double latest = 0;
      for (auto & [id, stats] : frames_) {
        const auto feedback_id = id == static_cast<unsigned>(quaternion_canid_) ||
                                 id == static_cast<unsigned>(bullet_speed_canid_);
        const auto rate_hz = (stats.count-stats.previous)/window;
        stats.previous = stats.count;
        if (!feedback_id) continue;
        const auto name = fmt::format("{}_0x{:X}_rtr{}", id & CAN_EFF_FLAG ? "ext" : "std",
          id & CAN_EFF_MASK, int(bool(id & CAN_RTR_FLAG)));
        auto row = raw_fields(stats.frame);
        row["count"] = stats.count;
        row["rate_hz"] = rate_hz;
        row["average_hz"] = stats.count/elapsed;
        row["age_ms"] = (now-stats.last)*1000;
        row["direction"] = "mcu_to_vision";
        row["direction_known"] = 1;
        data["can"][name] = row;
        if (stats.last > latest) {
          latest = stats.last;
        }
      }
      data["comm"]["observed_can_ids"] = frames_.size();
      data["comm"]["rx_active"] = int(latest > 0 && now-latest < 1);
      if (last_tx_time_ > 0) {
        data["tx"] = raw_fields(last_tx_);
        data["tx"]["valid"] = 1;
        data["tx"]["age_ms"] = (now-last_tx_time_)*1000;
        const auto unpack = [](uint8_t high, uint8_t low) {
          return static_cast<int16_t>((uint16_t(high) << 8) | low) / 1e4;
        };
        data["tx"]["control"] = int(last_tx_.data[0]);
        data["tx"]["shoot"] = int(last_tx_.data[1]);
        data["tx"]["yaw"] = unpack(last_tx_.data[2], last_tx_.data[3]);
        data["tx"]["pitch"] = unpack(last_tx_.data[4], last_tx_.data[5]);
        data["tx"]["horizon_distance"] = unpack(last_tx_.data[6], last_tx_.data[7]);
      }
      snapshot_ = data;
    }
    previous_rx = rx; previous_tx = tx; previous_time = now;
    plotter.plot(data);
  }
}
}  // namespace io
