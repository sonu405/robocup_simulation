#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include "trajectory.h"

class SingleDOFTest : public ::testing::Test {
 protected:
  const double eps = 1e-5;
};

TEST_F(SingleDOFTest, StaticHelpers) {
  EXPECT_EQ(SingleDOF::sgn(-10.5), -1.0);
  EXPECT_EQ(SingleDOF::sgn(0.0), 1.0);
  EXPECT_EQ(SingleDOF::sgn(7.2), 1.0);

  Segment seg{5.0, 2.0, 10.0, 0.0};  // accel=5, duration=2, vel_start=10, pos_start=0
  // dist = 10*2 + 0.5*5*4 = 20 + 10 = 30
  EXPECT_NEAR(SingleDOF::distanceOf(seg), 30.0, eps);
  // v_end = 10 + 5*2 = 20
  EXPECT_NEAR(SingleDOF::velocityAtEnd(seg), 20.0, eps);
}

TEST_F(SingleDOFTest, DefaultConstructor) {
  SingleDOF dof;
  EXPECT_EQ(dof.totalTime(), 0.0);
  EXPECT_TRUE(dof.get_segments().empty());
  EXPECT_EQ(dof.velocityAt(0.0), 0.0);
  EXPECT_EQ(dof.positionAt(0.0), 0.0);
}

TEST_F(SingleDOFTest, ZeroDisplacement) {
  SingleDOF dof(5.0, 5.0, 0.0, 10.0, 5.0);
  EXPECT_NEAR(dof.totalTime(), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(0.0), 0.0, eps);
  EXPECT_NEAR(dof.velocityAt(0.0), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(1.0), 0.0, eps);
}

TEST_F(SingleDOFTest, TriangularProfile) {
  // Short distance: max_vel cannot be reached
  double initial_pos = 0.0;
  double final_pos = 1.0;
  double initial_vel = 0.0;
  double max_vel = 100.0;
  double max_acc = 10.0;

  SingleDOF dof(initial_pos, final_pos, initial_vel, max_vel, max_acc);

  // Peak velocity: sqrt(dist * max_acc) = sqrt(10) ~ 3.162277
  double peak_vel = std::sqrt(1.0 * max_acc);
  double t_acc = peak_vel / max_acc;
  double expected_total_time = 2.0 * t_acc;

  EXPECT_NEAR(dof.totalTime(), expected_total_time, 1e-4);

  // At start
  EXPECT_NEAR(dof.velocityAt(0.0), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(0.0), 0.0, eps);

  // At peak
  EXPECT_NEAR(dof.velocityAt(t_acc), peak_vel, 1e-3);

  // At end
  EXPECT_NEAR(dof.velocityAt(dof.totalTime()), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(dof.totalTime()), 1.0, 1e-3);

  // Past end
  EXPECT_NEAR(dof.velocityAt(dof.totalTime() + 1.0), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(dof.totalTime() + 1.0), 1.0, 1e-3);
}

TEST_F(SingleDOFTest, TrapezoidalProfile) {
  // Long distance: reaches max_vel, cruises, then decelerates
  double initial_pos = 0.0;
  double final_pos = 100.0;
  double initial_vel = 0.0;
  double max_vel = 10.0;
  double max_acc = 5.0;

  SingleDOF dof(initial_pos, final_pos, initial_vel, max_vel, max_acc);

  // t_acc = 10 / 5 = 2s, dist_acc = 0.5 * 5 * 4 = 10m
  // t_dec = 2s, dist_dec = 10m
  // cruise_dist = 100 - 20 = 80m -> t_cruise = 80 / 10 = 8s
  // total time = 12s
  EXPECT_NEAR(dof.totalTime(), 12.0, 1e-3);

  // Check segments
  const auto& segs = dof.get_segments();
  ASSERT_EQ(segs.size(), 3u);

  // Accel segment
  EXPECT_NEAR(segs[0].accel, 5.0, eps);
  EXPECT_NEAR(segs[0].duration, 2.0, eps);

  // Cruise segment
  EXPECT_NEAR(segs[1].accel, 0.0, eps);
  EXPECT_NEAR(segs[1].duration, 8.0, eps);

  // Decel segment
  EXPECT_NEAR(segs[2].accel, -5.0, eps);
  EXPECT_NEAR(segs[2].duration, 2.0, eps);

  // Velocity queries
  EXPECT_NEAR(dof.velocityAt(0.0), 0.0, eps);
  EXPECT_NEAR(dof.velocityAt(1.0), 5.0, eps);
  EXPECT_NEAR(dof.velocityAt(2.0), 10.0, eps);
  EXPECT_NEAR(dof.velocityAt(6.0), 10.0, eps);
  EXPECT_NEAR(dof.velocityAt(10.0), 10.0, eps);
  EXPECT_NEAR(dof.velocityAt(11.0), 5.0, eps);
  EXPECT_NEAR(dof.velocityAt(12.0), 0.0, eps);

  // Position queries
  EXPECT_NEAR(dof.positionAt(0.0), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(2.0), 10.0, eps);   // 0.5*5*4
  EXPECT_NEAR(dof.positionAt(6.0), 50.0, eps);   // 10 + 10*4
  EXPECT_NEAR(dof.positionAt(10.0), 90.0, eps);  // 10 + 80
  EXPECT_NEAR(dof.positionAt(12.0), 100.0, eps); // 100
}

TEST_F(SingleDOFTest, NegativeDirectionMotion) {
  double initial_pos = 100.0;
  double final_pos = 20.0;
  double initial_vel = 0.0;
  double max_vel = 10.0;
  double max_acc = 5.0;

  SingleDOF dof(initial_pos, final_pos, initial_vel, max_vel, max_acc);

  // Total displacement is -80m
  // Expected time: t_acc = 2s (10m), t_dec = 2s (10m), t_cruise = 60/10 = 6s -> total 10s
  EXPECT_NEAR(dof.totalTime(), 10.0, 1e-3);

  // Velocity must be negative during movement
  EXPECT_NEAR(dof.velocityAt(1.0), -5.0, eps);
  EXPECT_NEAR(dof.velocityAt(5.0), -10.0, eps);
  EXPECT_NEAR(dof.velocityAt(9.0), -5.0, eps);
  EXPECT_NEAR(dof.velocityAt(10.0), 0.0, eps);

  // Positions are relative displacement (-80)
  EXPECT_NEAR(dof.positionAt(0.0), 0.0, eps);
  EXPECT_NEAR(dof.positionAt(10.0), -80.0, eps);
  EXPECT_NEAR(dof.positionAt(15.0), -80.0, eps);
}

TEST_F(SingleDOFTest, InitialNegativeVelocity) {
  // Moving forward (+50m), but initial velocity is negative (-10 m/s)
  // Max acc = 5 m/s^2. Must first brake to 0 velocity: duration = 10/5 = 2s
  SingleDOF dof(0.0, 50.0, -10.0, 20.0, 5.0);

  const auto& segs = dof.get_segments();
  ASSERT_GE(segs.size(), 2u);

  // First segment should be Case 1 (braking in normalized frame)
  EXPECT_NEAR(segs[0].duration, 2.0, eps);
  EXPECT_NEAR(dof.velocityAt(0.0), -10.0, eps);
  EXPECT_NEAR(dof.velocityAt(2.0), 0.0, eps);

  // Final position displacement should be +50
  EXPECT_NEAR(dof.positionAt(dof.totalTime()), 50.0, 1e-3);
  EXPECT_NEAR(dof.velocityAt(dof.totalTime()), 0.0, eps);
}

TEST_F(SingleDOFTest, InitialOverspeedVelocity) {
  // Initial velocity is 30 m/s, but max_vel is 20 m/s, max_acc = 5 m/s^2
  // Must first decelerate from 30 to 20 m/s (duration = (30-20)/5 = 2s)
  SingleDOF dof(0.0, 200.0, 30.0, 20.0, 5.0);

  const auto& segs = dof.get_segments();
  ASSERT_GE(segs.size(), 2u);

  // First segment is Case 3 (decelerating to max_vel)
  EXPECT_NEAR(segs[0].duration, 2.0, eps);
  EXPECT_NEAR(dof.velocityAt(0.0), 30.0, eps);
  EXPECT_NEAR(dof.velocityAt(2.0), 20.0, eps);

  // Reaches target
  EXPECT_NEAR(dof.positionAt(dof.totalTime()), 200.0, 1e-3);
  EXPECT_NEAR(dof.velocityAt(dof.totalTime()), 0.0, eps);
}

TEST_F(SingleDOFTest, IntegrationConsistency) {
  // Verify integral of velocity equals position
  SingleDOF dof(0.0, 50.0, 5.0, 15.0, 4.0);

  double T = dof.totalTime();
  double dt = 0.001;
  double pos_integrated = 0.0;

  for (double t = 0; t < T; t += dt) {
    pos_integrated += dof.velocityAt(t + 0.5 * dt) * dt;
  }

  double final_pos = dof.positionAt(T);
  EXPECT_NEAR(pos_integrated, final_pos, 1e-2);
}
