#include <gtest/gtest.h>
#include <cmath>
#include "LinearTrajectory.h"

class LinearTrajectoryTest : public ::testing::Test {
 protected:
  const double eps = 1e-4;
};

TEST_F(LinearTrajectoryTest, WrapAngleUnitTests) {
  // Test zero
  EXPECT_NEAR(wrapAngle(0.0), 0.0, eps);

  // Test inside (-pi, pi]
  EXPECT_NEAR(wrapAngle(M_PI / 2.0), M_PI / 2.0, eps);
  EXPECT_NEAR(wrapAngle(-M_PI / 2.0), -M_PI / 2.0, eps);

  // Test boundaries
  EXPECT_NEAR(wrapAngle(M_PI), M_PI, eps);
  EXPECT_NEAR(wrapAngle(-M_PI), M_PI, eps);  // -pi wraps to +pi

  // Test positive overflow
  EXPECT_NEAR(wrapAngle(3.0 * M_PI), M_PI, eps);
  EXPECT_NEAR(wrapAngle(2.5 * M_PI), M_PI / 2.0, eps);

  // Test negative overflow
  EXPECT_NEAR(wrapAngle(-3.0 * M_PI), M_PI, eps);
  EXPECT_NEAR(wrapAngle(-2.5 * M_PI), -M_PI / 2.0, eps);
}

TEST_F(LinearTrajectoryTest, BasicLinearMotion) {
  double start_time = 0.0;
  vec2 start_pos(10.0, 20.0);
  vec2 target_pos(50.0, 60.0);
  double current_theta = 0.0;
  vec2 initial_vel(0.0, 0.0);
  double initial_ang_vel = 0.0;
  double target_theta = M_PI / 2.0;

  LinearTrajectory traj(start_time, start_pos, target_pos, current_theta, initial_vel,
                         initial_ang_vel, target_theta);

  EXPECT_EQ(traj.getStart().x, 10.0);
  EXPECT_EQ(traj.getStart().y, 20.0);
  EXPECT_EQ(traj.getEnd().x, 50.0);
  EXPECT_EQ(traj.getEnd().y, 60.0);

  EXPECT_GT(traj.totalTime(), 0.0);
  EXPECT_GT(traj.totalAngTime(), 0.0);

  // At start
  vec2 p0 = traj.positionAt(0.0);
  EXPECT_NEAR(p0.x, 10.0, eps);
  EXPECT_NEAR(p0.y, 20.0, eps);

  // At end
  double T = traj.totalTime();
  vec2 pEnd = traj.positionAt(T);
  EXPECT_NEAR(pEnd.x, 50.0, 1e-2);
  EXPECT_NEAR(pEnd.y, 60.0, 1e-2);

  // Velocity at end should be zero
  vec2 vEnd = traj.velocityAt(T);
  EXPECT_NEAR(vEnd.x, 0.0, eps);
  EXPECT_NEAR(vEnd.y, 0.0, eps);
}

TEST_F(LinearTrajectoryTest, TimeOffsetHandling) {
  double start_time = 150.0;  // Sim clock at 150s
  vec2 start_pos(0.0, 0.0);
  vec2 target_pos(100.0, 0.0);

  LinearTrajectory traj(start_time, start_pos, target_pos, 0.0, vec2(0.0, 0.0), 0.0, 0.0);

  double T = traj.totalTime();

  // Querying at t = 150 (start time)
  vec2 pStart = traj.positionAt(start_time);
  EXPECT_NEAR(pStart.x, 0.0, eps);
  EXPECT_NEAR(pStart.y, 0.0, eps);

  // Querying at t = 150 + T (end time)
  vec2 pEnd = traj.positionAt(start_time + T);
  EXPECT_NEAR(pEnd.x, 100.0, 1e-2);
  EXPECT_NEAR(pEnd.y, 0.0, 1e-2);

  // Querying past end time
  vec2 pFuture = traj.positionAt(start_time + T + 10.0);
  EXPECT_NEAR(pFuture.x, 100.0, 1e-2);
  EXPECT_NEAR(pFuture.y, 0.0, 1e-2);
  vec2 vFuture = traj.velocityAt(start_time + T + 10.0);
  EXPECT_NEAR(vFuture.x, 0.0, eps);
  EXPECT_NEAR(vFuture.y, 0.0, eps);
}

TEST_F(LinearTrajectoryTest, AngularVelocityProfile) {
  double start_time = 10.0;
  double current_theta = 0.0;
  double target_theta = M_PI;  // Rotate by PI radians
  double initial_ang_vel = 0.0;

  LinearTrajectory traj(start_time, vec2(0, 0), vec2(10, 10), current_theta, vec2(0, 0),
                         initial_ang_vel, target_theta);

  double T_ang = traj.totalAngTime();
  EXPECT_GT(T_ang, 0.0);

  // Start angular velocity
  EXPECT_NEAR(traj.angVelocityAt(start_time), 0.0, eps);

  // End angular velocity
  EXPECT_NEAR(traj.angVelocityAt(start_time + T_ang), 0.0, eps);

  // Past end angular velocity
  EXPECT_NEAR(traj.angVelocityAt(start_time + T_ang + 5.0), 0.0, eps);
}
