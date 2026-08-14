#include <asio.hpp>

#include "Game.h"

using Clock = std::chrono::steady_clock;

int main() {
  double t_current, t_last;
  t_last = 0;

  Game soccer;

  while (soccer.Running()) {
    t_current = glfwGetTime();
    double dt = t_current - t_last;
    t_last = t_current;

    soccer.ProcessInput(dt, 50, 30, 0);
    soccer.Update(dt);
  }

  soccer.Exit();

  return 0;
}