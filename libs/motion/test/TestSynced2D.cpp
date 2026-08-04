#include <gtest/gtest.h>
#include <cmath>
#include "trajectory.h"
#include "glm/vec2.hpp"
#include "glm/geometric.hpp"

class Synced2DTest : public ::testing::Test {
 protected:
  const double eps = 1e-3;
};

TEST_F(Synced2DTest, DefaultConstructor) {
  Synced2D sync;
  EXPECT_EQ(sync.totalTime(), 0.0);
  EXPECT_EQ(sync.velocityAtX(0.0), 0.0);
  EXPECT_EQ(sync.velocityAtY(0.0), 0.0);
  EXPECT_EQ(sync.velocityAt(0.0), glm::vec2(0.0, 0.0));
  EXPECT_EQ(sync.positionAt(0.0), glm::vec2(0.0, 0.0));
}

TEST_F(Synced2DTest, PureXMotion) {
  glm::vec2 start(0.0, 0.0);
  glm::vec2 target(100.0, 0.0);
  glm::vec2 init_vel(0.0, 0.0);
  double max_vel = 20.0;
  double max_acc = 10.0;

  Synced2D sync(start, target, init_vel, max_vel, max_acc);

  EXPECT_GT(sync.totalTime(), 0.0);
  EXPECT_NEAR(sync.velocityAtY(0.0), 0.0, eps);
  EXPECT_NEAR(sync.velocityAtY(sync.totalTime() / 2.0), 0.0, eps);

  glm::vec2 final_pos = sync.positionAt(sync.totalTime());
  EXPECT_NEAR(final_pos.x, 100.0, eps);
  EXPECT_NEAR(final_pos.y, 0.0, eps);
}

TEST_F(Synced2DTest, PureYMotion) {
  glm::vec2 start(0.0, 0.0);
  glm::vec2 target(0.0, -80.0);
  glm::vec2 init_vel(0.0, 0.0);
  double max_vel = 20.0;
  double max_acc = 10.0;

  Synced2D sync(start, target, init_vel, max_vel, max_acc);

  EXPECT_GT(sync.totalTime(), 0.0);
  EXPECT_NEAR(sync.velocityAtX(0.0), 0.0, eps);
  EXPECT_NEAR(sync.velocityAtX(sync.totalTime() / 2.0), 0.0, eps);

  glm::vec2 final_pos = sync.positionAt(sync.totalTime());
  EXPECT_NEAR(final_pos.x, 0.0, eps);
  EXPECT_NEAR(final_pos.y, -80.0, eps);
}

TEST_F(Synced2DTest, DiagonalSynchronization) {
  glm::vec2 start(0.0, 0.0);
  glm::vec2 target(60.0, 80.0);  // 3-4-5 triangle: dist = 100
  glm::vec2 init_vel(0.0, 0.0);
  double max_vel = 10.0;
  double max_acc = 5.0;

  Synced2D sync(start, target, init_vel, max_vel, max_acc);

  double T = sync.totalTime();
  EXPECT_GT(T, 0.0);

  // Endpoint reach check
  glm::vec2 final_pos = sync.positionAt(T);
  EXPECT_NEAR(final_pos.x, 60.0, 1e-2);
  EXPECT_NEAR(final_pos.y, 80.0, 1e-2);

  // Speed limit check: ||v(t)|| <= max_vel + eps
  int num_samples = 100;
  for (int i = 0; i <= num_samples; ++i) {
    double t = (T * i) / num_samples;
    glm::vec2 vel = sync.velocityAt(t);
    double speed = glm::length(vel);
    EXPECT_LE(speed, max_vel + 1e-3);
  }
}

TEST_F(Synced2DTest, InitialVelocityVector) {
  glm::vec2 start(0.0, 0.0);
  glm::vec2 target(50.0, 50.0);
  glm::vec2 init_vel(-5.0, 10.0);
  double max_vel = 20.0;
  double max_acc = 10.0;

  Synced2D sync(start, target, init_vel, max_vel, max_acc);

  // Velocity at t=0 should match init_vel
  glm::vec2 v0 = sync.velocityAt(0.0);
  EXPECT_NEAR(v0.x, -5.0, eps);
  EXPECT_NEAR(v0.y, 10.0, eps);

  // Should successfully reach target displacement
  glm::vec2 final_pos = sync.positionAt(sync.totalTime());
  EXPECT_NEAR(final_pos.x, 50.0, 1e-2);
  EXPECT_NEAR(final_pos.y, 50.0, 1e-2);
}

TEST_F(Synced2DTest, VectorIntegrationConsistency) {
  glm::vec2 start(10.0, -20.0);
  glm::vec2 target(40.0, 30.0);
  glm::vec2 init_vel(2.0, -3.0);

  Synced2D sync(start, target, init_vel, 15.0, 8.0);

  double T = sync.totalTime();
  double dt = 0.001;
  glm::vec2 pos_integrated(0.0, 0.0);

  for (double t = 0; t < T; t += dt) {
    pos_integrated += sync.velocityAt(t + 0.5 * dt) * (float)dt;
  }

  glm::vec2 final_pos = sync.positionAt(T);
  EXPECT_NEAR(pos_integrated.x, final_pos.x, 0.05);
  EXPECT_NEAR(pos_integrated.y, final_pos.y, 0.05);
}
