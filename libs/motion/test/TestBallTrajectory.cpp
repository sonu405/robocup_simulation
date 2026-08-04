#include <gtest/gtest.h>
#include <cmath>
#include "BallTrajectory.h"
#include "GameConfig.h"
#include "glm/vec2.hpp"
#include "glm/geometric.hpp"

class BallTrajectoryTest : public ::testing::Test {
 protected:
  const double eps = 1e-3;
};

TEST_F(BallTrajectoryTest, TwoPhasePhysicsTimeAndDistance) {
  double t_shoot = 0.0;
  double v_shoot = 100.0;
  vec2 kick_pos(0.0, 0.0);
  vec2 kick_dir(1.0, 0.0);
  double ball_radius = 12.5;

  BallTrajectory ball(t_shoot, v_shoot, kick_pos, kick_dir, ball_radius);

  // Expected switch time: (0.6 * 100 - 100) / (-50) = -40 / -50 = 0.8s
  // Expected v_switch = 60.0 m/s
  // Expected rolling stop time: -60 / (-20) = 3.0s
  // Expected total time: 0.8 + 3.0 = 3.8s
  EXPECT_NEAR(ball.totalTime(), 3.8, eps);

  // Start position
  EXPECT_EQ(ball.getStart(), kick_pos);

  // Velocity during sliding phase (t = 0.4s)
  // v = 100 - 50 * 0.4 = 80 m/s
  vec2 v_slide = ball.velocityAt(0.4);
  EXPECT_NEAR(v_slide.x, 80.0, eps);
  EXPECT_NEAR(v_slide.y, 0.0, eps);

  // Position during sliding phase (t = 0.4s)
  // d = 100*0.4 + 0.5*(-50)*(0.16) = 40 - 4 = 36 m
  vec2 p_slide = ball.positionAt(0.4);
  EXPECT_NEAR(p_slide.x, 36.0, eps);
  EXPECT_NEAR(p_slide.y, 0.0, eps);

  // At switch point (t = 0.8s)
  // v = 60 m/s
  // d_switch = 100*0.8 + 0.5*(-50)*(0.64) = 80 - 16 = 64 m
  vec2 v_switch = ball.velocityAt(0.8);
  EXPECT_NEAR(v_switch.x, 60.0, eps);
  vec2 p_switch = ball.positionAt(0.8);
  EXPECT_NEAR(p_switch.x, 64.0, eps);

  // Velocity during rolling phase (t = 0.8 + 1.0 = 1.8s)
  // v = 60 - 20 * 1.0 = 40 m/s
  // d_roll = 60*1 + 0.5*(-20)*1 = 50 m -> d_total = 64 + 50 = 114 m
  vec2 v_roll = ball.velocityAt(1.8);
  EXPECT_NEAR(v_roll.x, 40.0, eps);
  vec2 p_roll = ball.positionAt(1.8);
  EXPECT_NEAR(p_roll.x, 114.0, eps);

  // At total stop time (t = 3.8s)
  // v = 0 m/s
  // d_roll_final = 60*3 + 0.5*(-20)*9 = 180 - 90 = 90 m -> d_total = 64 + 90 = 154 m
  vec2 v_stop = ball.velocityAt(3.8);
  EXPECT_NEAR(v_stop.x, 0.0, eps);
  vec2 p_stop = ball.positionAt(3.8);
  EXPECT_NEAR(p_stop.x, 154.0, eps);

  // Past total stop time (t = 5.0s) -> should remain stationary
  vec2 v_stationary = ball.velocityAt(5.0);
  EXPECT_NEAR(v_stationary.x, 0.0, eps);
  vec2 p_stationary = ball.positionAt(5.0);
  EXPECT_NEAR(p_stationary.x, 154.0, eps);

  // getEnd() matches position at total time
  EXPECT_NEAR(ball.getEnd().x, 154.0, eps);
  EXPECT_NEAR(ball.getEnd().y, 0.0, eps);
}

TEST_F(BallTrajectoryTest, DirectionNormalization) {
  // Test unnormalized direction vector (3, 4) -> length 5
  BallTrajectory ball(0.0, 100.0, vec2(10.0, 20.0), vec2(3.0, 4.0), 12.5);

  vec2 v0 = ball.velocityAt(0.0);
  // Initial velocity magnitude = 100. Direction should be (0.6, 0.8)
  EXPECT_NEAR(v0.x, 60.0, eps);
  EXPECT_NEAR(v0.y, 80.0, eps);
}

TEST_F(BallTrajectoryTest, AngularVelocityRampAndRoll) {
  double v_shoot = 100.0;
  double radius = 10.0;
  BallTrajectory ball(0.0, v_shoot, vec2(0, 0), vec2(1, 0), radius);

  // t_switch = 0.8s, v_switch = 60 m/s -> omega_switch = 60 / 10 = 6 rad/s
  // Sliding phase (t = 0.4s): linear ramp = 6 * (0.4 / 0.8) = 3.0 rad/s
  EXPECT_NEAR(ball.angVelocityAt(0.4), 3.0, eps);

  // Rolling phase (t = 1.8s): speed = 40 m/s -> omega = 40 / 10 = 4.0 rad/s
  EXPECT_NEAR(ball.angVelocityAt(1.8), 4.0, eps);

  // Stopped state (t >= 3.8s): speed = 0 -> omega = 0
  EXPECT_NEAR(ball.angVelocityAt(4.0), 0.0, eps);
}

TEST_F(BallTrajectoryTest, RemainingStopTime) {
  BallTrajectory ball(10.0, 100.0, vec2(0, 0), vec2(1, 0), 12.5);
  // Total duration is 3.8s. Shoot at 10.0s -> stops at 13.8s.

  EXPECT_NEAR(ball.remStopTime(5.0), 8.8, eps);   // Before shoot (13.8 - 5.0)
  EXPECT_NEAR(ball.remStopTime(10.0), 3.8, eps);  // At shoot
  EXPECT_NEAR(ball.remStopTime(11.8), 2.0, eps);  // During movement
  EXPECT_NEAR(ball.remStopTime(13.8), 0.0, eps);  // At stop
  EXPECT_NEAR(ball.remStopTime(15.0), 0.0, eps);  // After stop
}

TEST_F(BallTrajectoryTest, BallRollTimeCalculation) {
  BallTrajectory ball(0.0, 100.0, vec2(0, 0), vec2(1, 0), 12.5);

  // Distance of 36m from start (which was reached at t = 0.4s in sliding phase)
  double t_calc1 = ball.ballRollTime(vec2(36.0, 0.0), vec2(100.0, 0.0), vec2(0.0, 0.0));
  EXPECT_NEAR(t_calc1, 0.4, eps);

  // Distance in rolling phase: 114m from start (reached at t = 1.8s)
  double t_calc2 = ball.ballRollTime(vec2(114.0, 0.0), vec2(100.0, 0.0), vec2(0.0, 0.0));
  EXPECT_NEAR(t_calc2, 1.8, eps);
}
