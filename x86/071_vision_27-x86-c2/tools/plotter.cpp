#include "plotter.hpp"

#include <arpa/inet.h>   // htons, inet_addr
#include <sys/socket.h>  // socket, sendto
#include <unistd.h>      // close
#include <cmath>
#include <functional>
#include <stdexcept>

namespace tools
{
Plotter::Plotter(std::string host, uint16_t port, std::string format, std::string prefix)
: format_(std::move(format)), prefix_(std::move(prefix))
{
  if (format_ != "json" && format_ != "influx") throw std::invalid_argument("Unknown plot format");
  socket_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (socket_ < 0) throw std::runtime_error("Cannot create telemetry UDP socket");

  destination_.sin_family = AF_INET;
  destination_.sin_port = ::htons(port);
  destination_.sin_addr.s_addr = ::inet_addr(host.c_str());
}

Plotter::~Plotter() { ::close(socket_); }

void Plotter::plot(const nlohmann::json & json)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto send = [this](const std::string & data) {
    if (::sendto(socket_, data.c_str(), data.length(), 0,
        reinterpret_cast<sockaddr *>(&destination_), sizeof(destination_)) != static_cast<ssize_t>(data.size()))
      ++errors_;
  };
  if (format_ == "json") { send(json.dump()); return; }
  const auto escape = [](const std::string & text) {
    std::string out;
    for (char c : text) {
      if (c == ' ' || c == ',' || c == '=' || c == '\\') out += '\\';
      out += c;
    }
    return out;
  };
  std::function<void(const nlohmann::json &, const std::string &)> emit;
  emit = [&](const nlohmann::json & object, const std::string & path) {
    std::string fields;
    for (const auto & [key, value] : object.items()) {
      if (value.is_object()) { emit(value, path + "/" + key); continue; }
      if (!value.is_number() && !value.is_boolean()) continue;
      if (value.is_number_float() && !std::isfinite(value.get<double>())) continue;
      if (!fields.empty()) fields += ',';
      fields += escape(key) + "=" + (value.is_boolean() ? (value.get<bool>() ? "1" : "0") : value.dump());
    }
    if (!fields.empty()) send(escape(path) + " " + fields);
  };
  emit(json, prefix_);
}

}  // namespace tools
