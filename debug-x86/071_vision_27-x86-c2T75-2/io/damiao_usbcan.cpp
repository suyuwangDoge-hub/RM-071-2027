#include "damiao_usbcan.hpp"

#include <algorithm>
#include <cerrno>
#include <stdexcept>
#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "tools/logger.hpp"

namespace io
{
namespace damiao
{
std::array<uint8_t, 30> encode(const can_frame & frame)
{
  const bool extended = frame.can_id & CAN_EFF_FLAG;
  const auto id = frame.can_id & CAN_EFF_MASK;
  if (frame.can_dlc > 8 || (frame.can_id & CAN_ERR_FLAG) || (!extended && id > CAN_SFF_MASK))
    throw std::invalid_argument("Invalid classic CAN frame");
  std::array<uint8_t, 30> bytes{};
  bytes[0] = 0x55;
  bytes[1] = 0xaa;
  bytes[2] = 30;
  bytes[3] = 1;  // Forward once and request adapter TX status (not an ECU acknowledgement).
  bytes[4] = 1;
  bytes[8] = 10;
  bytes[12] = extended;
  for (int i = 0; i < 4; ++i) bytes[13 + i] = id >> (8 * i);
  bytes[17] = bool(frame.can_id & CAN_RTR_FLAG);
  bytes[18] = frame.can_dlc;
  if (!bytes[17]) std::copy_n(frame.data, frame.can_dlc, bytes.begin() + 21);
  // The classic module's 30-byte protocol does not check the final reserved byte.
  return bytes;
}

std::array<uint8_t, 5> bitrate_command(int bitrate)
{
  constexpr int rates[] = {1000000, 800000, 666000, 500000, 400000, 250000, 200000,
                          125000, 100000, 80000, 50000, 40000, 20000, 10000, 5000};
  auto it = std::find(std::begin(rates), std::end(rates), bitrate);
  if (it == std::end(rates)) throw std::invalid_argument("Unsupported DM CAN bitrate");
  return {0x55, 0x05, static_cast<uint8_t>(it - rates), 0xaa, 0x55};
}

std::vector<Packet> Parser::feed(const uint8_t * data, size_t size)
{
  pending_.insert(pending_.end(), data, data + size);
  std::vector<Packet> result;
  size_t i = 0;
  while (i + 16 <= pending_.size()) {
    const auto * p = pending_.data() + i;
    const uint8_t cmd = p[1];
    const bool known = cmd == 0 || cmd == 1 || cmd == 2 || cmd == 3 || cmd == 0x11 ||
                       cmd == 0x12 || cmd == 0x13 || cmd == 0xee;
    const uint32_t id = uint32_t(p[3]) | uint32_t(p[4]) << 8 | uint32_t(p[5]) << 16 |
                        uint32_t(p[6]) << 24;
    const bool extended = p[2] & 0x40;
    const auto dlc = p[2] & 0x3f;
    if (p[0] != 0xaa || p[15] != 0x55 || !known ||
        (cmd == 0x11 && (dlc > 8 || id > (extended ? CAN_EFF_MASK : CAN_SFF_MASK)))) {
      ++i;
      ++discarded_bytes;
      continue;
    }
    Packet packet{cmd, {}};
    if (cmd == 0x11) {
      packet.frame.can_id = id | (extended ? CAN_EFF_FLAG : 0) |
                            ((p[2] & 0x80) ? CAN_RTR_FLAG : 0);
      packet.frame.can_dlc = dlc;
      if (!(packet.frame.can_id & CAN_RTR_FLAG)) std::copy_n(p + 7, dlc, packet.frame.data);
    }
    result.push_back(packet);
    i += 16;
  }
  pending_.erase(pending_.begin(), pending_.begin() + i);
  // At most 15 bytes remain between reads; corrupt input cannot grow the buffer indefinitely.
  return result;
}
}  // namespace damiao

DamiaoUSBCAN::DamiaoUSBCAN(
  const std::string & port, int baud, int bitrate,
  std::function<void(const can_frame &)> callback)
: callback_(std::move(callback)), bitrate_(bitrate)
{
  if (baud <= 0) throw std::invalid_argument("DM serial baud must be positive");
  if (bitrate) damiao::bitrate_command(bitrate);  // Validate before opening the device.
  serial_.setPort(port);
  serial_.setBaudrate(baud);
  auto timeout = serial::Timeout::simpleTimeout(10);
  serial_.setTimeout(timeout);
  open_port();  // Fail immediately on a busy device instead of consuming another reader's bytes.
  try { thread_ = std::thread([this] {
    damiao::Parser parser;
    while (!quit_) {
      try {
        size_t count = 0;
        std::array<uint8_t, 4096> bytes{};
        {
          std::lock_guard<std::mutex> lock(serial_mutex_);
          if (!serial_.isOpen()) {
            open_port();
            parser = damiao::Parser{};
          }
          pollfd endpoint{lock_fd_, POLLIN, 0};
          if (::poll(&endpoint, 1, 0) > 0 && (endpoint.revents & (POLLHUP | POLLERR | POLLNVAL)))
            throw std::runtime_error("USB-CAN device disconnected");
          const auto available = serial_.available();
          if (available) count = serial_.read(bytes.data(), std::min(available, bytes.size()));
        }
        rx_bytes += count;
        for (const auto & packet : parser.feed(bytes.data(), count)) {
          if (packet.command == 0x11) {
            ++rx_frames;
            callback_(packet.frame);
          } else if (packet.command == 0x12) {
            ++tx_acks;
          } else if (packet.command == 1 || packet.command == 2 || packet.command == 3 ||
                     packet.command == 0xee) {
            ++adapter_errors;
          }
        }
        discarded_bytes = parser.discarded_bytes;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      } catch (const std::exception & e) {
        connected = false;
        ++adapter_errors;
        tools::logger()->warn("[DM CAN] {}", e.what());
        {
          std::lock_guard<std::mutex> lock(serial_mutex_);
          close_port();
        }
        for (int i = 0; i < 50 && !quit_; ++i)
          std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
  }); } catch (...) { close_port(); throw; }
}

DamiaoUSBCAN::~DamiaoUSBCAN()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  close_port();
}

void DamiaoUSBCAN::open_port()
{
  lock_fd_ = ::open(serial_.getPort().c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK);
  if (lock_fd_ < 0) throw std::runtime_error("Cannot open USB-CAN device (missing or busy): " + serial_.getPort());
  if (::flock(lock_fd_, LOCK_EX | LOCK_NB) < 0) {
    ::close(lock_fd_); lock_fd_ = -1;
    throw std::runtime_error("USB-CAN device busy: stop the other communication monitor first");
  }
  try {
    serial_.open();
    if (::ioctl(lock_fd_, TIOCEXCL) < 0) throw std::runtime_error("Cannot exclusively lock USB-CAN device");
    int lines = TIOCM_DTR | TIOCM_RTS;
    if (::ioctl(lock_fd_, TIOCMBIS, &lines) < 0 && errno != ENOTTY && errno != EINVAL)
      throw std::runtime_error("Cannot set USB-CAN modem control lines");
    if (bitrate_) {
      const auto cmd = damiao::bitrate_command(bitrate_);
      if (serial_.write(cmd.data(), cmd.size()) != cmd.size())
        throw std::runtime_error("Short DM bitrate configuration write");
    }
    connected = true;
    tools::logger()->info("[DM CAN] USB serial opened exclusively; waiting for CAN frames");
  } catch (...) { close_port(); throw; }
}

void DamiaoUSBCAN::close_port()
{
  connected = false;
  if (lock_fd_ >= 0) ::ioctl(lock_fd_, TIOCNXCL);
  if (serial_.isOpen()) serial_.close();
  if (lock_fd_ >= 0) { ::close(lock_fd_); lock_fd_ = -1; }
}

void DamiaoUSBCAN::write(const can_frame & frame)
{
  const auto bytes = damiao::encode(frame);
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!connected || !serial_.isOpen()) throw std::runtime_error("DM USB serial disconnected");
  if (serial_.write(bytes.data(), bytes.size()) != bytes.size())
    throw std::runtime_error("Short DM USB serial write");
}
}  // namespace io
