#include "MouseMode.h"

#include "GameConfig.h"
#include "SystemConstants.h"
#include "LinearTrajectory.h"

MouseMode::MouseMode(GameContext& ctx, std::shared_ptr<EventBus> bus): ctx_(ctx) {
  m_MouseClickConn = bus->Subscribe<MouseClickEvent>(
      [this](const MouseClickEvent& e) { 
        onMouseClick(e);
      });

  ctx.team1_players.push_back(Robot(
      0, ctx.sim_clock,
      vec2(SystemConstants::screen_width * 0.4f,
           SystemConstants::screen_height * 0.2f - GameConfig::player_radius),
      GameConfig::player_radius,
      vec2(GameConfig::player_velocity, GameConfig::player_velocity),
      ctx.resource_manager.GetTexture("robot"), false));
}

void MouseMode::onUpdate(GameContext& ctx, double dt) const {

  auto& [sim_clock, team1_players, _res, _ball] = ctx;
  auto& robot = team1_players[0];
    
  if (robot.trajectory) {
    robot.velocity = robot.trajectory->velocityAt(sim_clock);
    robot.ang_vel = robot.trajectory->angVelocityAt(sim_clock);

    robot.position += (float)dt * robot.velocity;
    robot.rotation += robot.ang_vel * dt;
  }
}

void MouseMode::onMouseClick(const MouseClickEvent& e) {
  auto& robot = ctx_.team1_players[0];
  vec2 new_target = e.coordinates - vec2(robot.radius, robot.radius);
  robot.setTarget(new_target);

  vec2 initial_vel = robot.trajectory ? robot.trajectory->velocityAt(ctx_.sim_clock) : robot.velocity;
  double initial_ang_vel = robot.trajectory ? robot.trajectory->angVelocityAt(ctx_.sim_clock) : robot.ang_vel;

  robot.trajectory = std::make_unique<LinearTrajectory>(LinearTrajectory(
      ctx_.sim_clock, robot.position, robot.getTarget(), robot.rotation,
      initial_vel, initial_ang_vel, robot.getTargetRotation()));
}