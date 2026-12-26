#include "exiter.hpp"

#include <csignal>
#include <stdexcept>

namespace tools
{
volatile std::sig_atomic_t exit_ = 0;
volatile std::sig_atomic_t exit_signal_ = 0;
bool exiter_inited_ = false;

namespace
{
void handle_exit_signal(int signal_number)
{
  exit_signal_ = signal_number;
  exit_ = 1;
}
}  // namespace

Exiter::Exiter()
{
  if (exiter_inited_) throw std::runtime_error("Multiple Exiter instances!");
  std::signal(SIGINT, handle_exit_signal);
  std::signal(SIGTERM, handle_exit_signal);
  exiter_inited_ = true;
}

bool Exiter::exit() const { return exit_; }
int Exiter::signal_number() const { return exit_signal_; }

}  // namespace tools
