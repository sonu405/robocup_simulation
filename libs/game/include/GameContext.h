#pragma once
#include <vector>

#include "Ball.h"
#include "ResourceManager.h"
#include "Robot.h"

struct GameContext {
  double sim_clock;
  std::vector<Robot> team1_players;
  ResourceManager& resource_manager;
  Ball ball;

  GameContext(double sim_clock, Ball ball, ResourceManager& resource_manager)
      : sim_clock(sim_clock), ball(std::move(ball)), resource_manager(resource_manager) {}
};