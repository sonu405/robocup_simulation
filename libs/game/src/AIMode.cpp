#include "AIMode.h"

#include "GameConfig.h"
#include "SystemConstants.h"
#include "BallTrajectory.h"

AIMode::AIMode(GameContext& ctx, std::shared_ptr<EventBus> bus) {
  // Team 1 players
  // Initialize 4 players at 4 corners of the field.

  std::vector<vec2> player_positions;
  // player_positions.push_back(
  //     vec2(SystemConstants::screen_width * 0.1f,
  //          SystemConstants::screen_height * 0.1f -
  //          GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.4f,
           SystemConstants::screen_height * 0.2f - GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.7f,
           SystemConstants::screen_height * 0.3f - GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.6f,
           SystemConstants::screen_height * 0.4f - GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.5f,
           SystemConstants::screen_height * 0.5f - GameConfig::player_radius));
  // player_positions.push_back(
  //     vec2(SystemConstants::screen_width * 0.4f,
  //          SystemConstants::screen_height * 0.6f -
  //          GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.3f,
           SystemConstants::screen_height * 0.7f - GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.7f,
           SystemConstants::screen_height * 0.2f - GameConfig::player_radius));
  // player_positions.push_back(
  //     vec2(SystemConstants::screen_width * 0.95f,
  //          SystemConstants::screen_height * 0.9f -
  //          GameConfig::player_radius));
  // player_positions.push_back(
  //     vec2(SystemConstants::screen_width * 0.1f,
  //          SystemConstants::screen_height * 0.05f -
  //  GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.95f,
           SystemConstants::screen_height * 0.9f - GameConfig::player_radius));
  player_positions.push_back(
      vec2(SystemConstants::screen_width * 0.1f,
           SystemConstants::screen_height * 0.05f - GameConfig::player_radius));

  for (int i = 0; i < player_positions.size(); i++) {
    ctx.team1_players.push_back(
        Robot(i, ctx.sim_clock, player_positions[i], GameConfig::player_radius, vec2(GameConfig::player_velocity, GameConfig::player_velocity),
              ctx.resource_manager.GetTexture("robot"), false));
  }

  // Ball
  vec2 ballPos = player_positions[0] +
                 vec2(GameConfig::player_radius * 2.0f + 5.0f,
                      GameConfig::player_radius - GameConfig::ball_radius);
  ctx.ball = Ball(ctx.sim_clock, ballPos, GameConfig::ball_radius,
                  vec2(GameConfig::initial_ball_velocity.first,
                       GameConfig::initial_ball_velocity.second),
                  ctx.resource_manager.GetTexture("face"), true);
  ctx.ball.trajectory = std::make_unique<BallTrajectory>(BallTrajectory(
      ctx.sim_clock, 0, ctx.ball.position, vec2(1.0f, 1.0f), ctx.ball.radius));
}

void AIMode::onUpdate(GameContext& ctx, double dt) const {

}