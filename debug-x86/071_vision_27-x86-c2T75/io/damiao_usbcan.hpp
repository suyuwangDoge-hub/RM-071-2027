#pragma once

#include <linux/can.h>
#include <serial/serial.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace io
{
namespace damiao
{
// USB2CAN (classic CAN), not USB2CANFD. USB integers are little-endian.
// Wire reference: dmBots/motor-sdk, Python例程/u2can/DM_CAN.py.
struct Packet
{
  uint8_t command;
  can_frame frame;
};

std::array<uint8_t, 30> encode(const can_frame & frame);
std::array<uint8_t, 5> bitrate_command(int bitrate);

class Parser
{
public:
  std::vector<Packet> feed(const uint8_t * data, size_t size);
  uint64_t discarded_bytes = 0;

private:
  std::vector<uint8_t> pending_;
};
}  // namespace damiao

class DamiaoUSBCAN
{
public:
  DamiaoUSBCAN(
    const std::string & port, int baud, int bitrate,
    std::function<void(const can_frame &)> callback);
  ~DamiaoUSBCAN();
  void write(const can_frame & frame);

  std::atomic<bool> connected{false};
  std::atomic<uint64_t> rx_bytes{0}, rx_frames{0}, discarded_bytes{0};
  std::atomic<uint64_t> tx_acks{0}, adapter_errors{0};

private:
  serial::Serial serial_;
  std::mutex serial_mutex_;
  std::atomic<bool> quit_{false};
  std::function<void(const can_frame &)> callback_;
  // Last member: the worker must stop before any state it uses is destroyed.
  std::thread thread_;
  int lock_fd_ = -1;
  int bitrate_ = 0;
  void open_port();
  void close_port();
};
}  // namespace io
