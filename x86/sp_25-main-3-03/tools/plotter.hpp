#ifndef TOOLS__PLOTTER_HPP
#define TOOLS__PLOTTER_HPP

#include <netinet/in.h>  // sockaddr_in

#include <mutex>
#include <nlohmann/json.hpp>
#include <string>

namespace tools
{
class Plotter
{
public:
  Plotter(std::string host = "127.0.0.1", uint16_t port = 9870,
          std::string format = "json", std::string prefix = "project");

  ~Plotter();

  void plot(const nlohmann::json & json);
  uint64_t errors() const { return errors_; }

private:
  int socket_;
  sockaddr_in destination_;
  std::mutex mutex_;
  std::string format_, prefix_;
  uint64_t errors_ = 0;
};

}  // namespace tools

#endif  // TOOLS__PLOTTER_HPP
