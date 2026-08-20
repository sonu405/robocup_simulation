#include <asio.hpp>
#include <iostream>
using Clock = std::chrono::steady_clock;

#include "Host.h"
#include "Timing.h"

int main() {
  RegisterClock(Host::HostClockFunction);
  Host host;

  while (host.Running()) {
    host.LoopStep();
  }

  host.Exit();
  return 0;
}