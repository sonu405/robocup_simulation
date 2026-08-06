#include "Pass.h"

#include <random>
#include <vector>

#include "Ball.h"
#include "BallTrajectory.h"
#include "GameConfig.h"
#include "glm/detail/type_vec.hpp"

using std::vector;

vector<Pass> PassStrategy::generateCandidatePasses(Robot& shooter, Robot& receiver, Ball* ball,
                                                   int num_samples) {
  std::vector<Pass> candidates;

  // Rough duration for circle sizing: aim at receiver's CURRENT position,
  // not the eventual sampled target
  BallTrajectory* ball_traj =
      dynamic_cast<BallTrajectory*>(ball->trajectory.get());

  double approx_duration = ball_traj->ballRollTime(
      receiver.position, vec2(GameConfig::ball_kick_speed, 0.0f),
      ball->position);

  Robot::ReachablityCircle circle =
      receiver.receiverReachabilityCircle(approx_duration);

  for (int i = 0; i < num_samples; ++i) {
    vec2 target = sampleInCircle(circle);

    double actual_duration = ball_traj->ballRollTime(
        target, vec2(GameConfig::ball_kick_speed, 0.0f), ball->position);

    BallTrajectory receiving_model(0.0, GameConfig::ball_kick_speed, ball->position, target-ball->position, GameConfig::ball_radius);

    candidates.push_back(
        Pass{
            .source = ball->position,
            .target = target,  
            .duration = actual_duration,
            .kick_speed = GameConfig::ball_kick_speed,
            .receiving_speed = glm::length(receiving_model.velocityAt(actual_duration)), 
            .shooting_robot = &shooter,
            .receiving_robot = &receiver      
        }
    );
  }
  return candidates;
}

vec2 PassStrategy::sampleInCircle(const Robot::ReachablityCircle circle) {
  std::uniform_real_distribution<double> angleDist(0.0, 2.0 * M_PI);
  std::uniform_real_distribution<double> uDist(0.0, 1.0);
  double theta = angleDist(gen);

  double r = circle.radius * std::sqrt(uDist(gen));
  return circle.centre + vec2(r * std::cos(theta), r * std::sin(theta));
}