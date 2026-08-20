#include "MouseMode.h"

#include "Game.h"
#include "GameConfig.h"
#include "LinearTrajectory.h"
#include "SystemConstants.h"

MouseMode::MouseMode(GameContext& ctx, std::shared_ptr<EventBus> bus) : ctx_(ctx) {
  m_MouseClickConn =
      bus->Subscribe<MouseClickEvent>([this](const MouseClickEvent& e) { onMouseClick(e); });

  vec2 robot_pos = vec2(
      Game::pixelsToMeters(SystemConstants::screen_width * 0.4f),
      Game::pixelsToMeters(SystemConstants::screen_height * 0.2f) - GameConfig::player_radius);

  ctx.team1_players.push_back(Robot(0, ctx.sim_clock, robot_pos, GameConfig::player_radius,
                                    vec2(GameConfig::player_velocity, GameConfig::player_velocity),
                                    ctx.resource_manager.GetTexture("robot"), false));
}

void MouseMode::onUpdate(GameContext& ctx, double dt) const {
#warning "Set C++26 to use underscores"
  auto& [sim_clock, team1_players, bbb, ccc] = ctx;
  auto& robot = team1_players[0];

  vec2 initial_vel = robot.trajectory->velocityAt(sim_clock);
  double initial_ang_vel = robot.trajectory->angVelocityAt(sim_clock);

  robot.trajectory = std::make_unique<LinearTrajectory>(
      LinearTrajectory(sim_clock, robot.position, robot.getTarget(), robot.rotation, initial_vel,
                       initial_ang_vel, robot.getTargetRotation()));

  robot.velocity = robot.trajectory->velocityAt(sim_clock);
  robot.ang_vel = robot.trajectory->angVelocityAt(sim_clock);

  robot.position += (float)dt * robot.velocity;
  robot.rotation += robot.ang_vel * dt;
}

void MouseMode::onMouseClick(const MouseClickEvent& e) {
  auto& robot = ctx_.team1_players[0];
  vec2 click_pos = Game::pixelsToMeters(e.coordinates);
  vec2 new_target = click_pos - vec2(robot.radius, robot.radius);
  robot.setTarget(new_target);
}