#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include "SpliceTrajectory.h"
#include "GameConfig.h"
#include "glm/vec2.hpp"

class SpliceTrajectoryTest : public ::testing::Test {
 protected:
  const double eps = 1e-3;
};

TEST_F(SpliceTrajectoryTest, SplicedSegmentTransition) {
  vec2 start(0.0, 0.0);
  vec2 inter_target(20.0, 0.0);
  vec2 final_target(100.0, 50.0);
  vec2 init_vel(0.0, 0.0);
  double start_time = 10.0;
  double cutoff = 0.200;  // 200ms

  Synced2D seg1(start, inter_target, init_vel);

  vec2 seg2_start = start + seg1.positionAt(cutoff);
  vec2 seg1_vel_at_cutoff = seg1.velocityAt(cutoff);

  Synced2D seg2(seg2_start, final_target, seg1_vel_at_cutoff);

  SingleDOF thetaDOF(0.0, M_PI, 0.0, GameConfig::robot_max_ang_velocity,
                     GameConfig::robot_max_ang_acceleration);

  SpliceTrajectory splice(seg1, seg2, start_time, start, final_target, thetaDOF,
                           inter_target, cutoff);

  // Check getters
  EXPECT_EQ(splice.getStart(), start);
  EXPECT_EQ(splice.getEnd(), final_target);
  EXPECT_EQ(splice.getIntermediateTarget(), inter_target);

  double expected_total = cutoff + seg2.totalTime();
  EXPECT_NEAR(splice.totalTime(), expected_total, eps);

  // Position before cutoff (t = start_time + 0.1s)
  vec2 p_seg1 = splice.positionAt(start_time + 0.1);
  vec2 expected_p_seg1 = start + seg1.positionAt(0.1);
  EXPECT_NEAR(p_seg1.x, expected_p_seg1.x, eps);
  EXPECT_NEAR(p_seg1.y, expected_p_seg1.y, eps);

  // Velocity before cutoff (t = start_time + 0.1s)
  vec2 v_seg1 = splice.velocityAt(start_time + 0.1);
  vec2 expected_v_seg1 = seg1.velocityAt(0.1);
  EXPECT_NEAR(v_seg1.x, expected_v_seg1.x, eps);
  EXPECT_NEAR(v_seg1.y, expected_v_seg1.y, eps);

  // Position at cutoff boundary (t = start_time + cutoff)
  // seg1 position at cutoff should match seg2 position at 0
  vec2 p_cutoff = splice.positionAt(start_time + cutoff);
  EXPECT_NEAR(p_cutoff.x, seg2_start.x, eps);
  EXPECT_NEAR(p_cutoff.y, seg2_start.y, eps);

  // Position after cutoff (t = start_time + cutoff + 0.5s)
  vec2 p_seg2 = splice.positionAt(start_time + cutoff + 0.5);
  vec2 expected_p_seg2 = seg2_start + seg2.positionAt(0.5);
  EXPECT_NEAR(p_seg2.x, expected_p_seg2.x, eps);
  EXPECT_NEAR(p_seg2.y, expected_p_seg2.y, eps);

  // Position at end of full trajectory
  vec2 p_end = splice.positionAt(start_time + splice.totalTime());
  EXPECT_NEAR(p_end.x, final_target.x, 1e-2);
  EXPECT_NEAR(p_end.y, final_target.y, 1e-2);
}

TEST_F(SpliceTrajectoryTest, GeneratorCandidateProduction) {
  std::mt19937 rng(12345);

  vec2 start(0.0, 0.0);
  vec2 target(200.0, 100.0);
  vec2 init_vel(0.0, 0.0);

  SpliceTrajectoryGen::SpliceGenRequest req{
      .start = start,
      .target = target,
      .initial_vel = init_vel,
      .rotation = 0.0,
      .target_rotation = 0.0,
      .initial_ang_vel = 0.0,
      .last_chosen_intermediate_point = std::nullopt,
      .cutoff = 0.200,
      .start_time = 0.0,
      .random_gen = rng};

  SpliceTrajectoryGen gen(req);

  // Should have generated 5 candidate intermediate points
  int generated_count = 0;
  while (auto opt_traj = gen.generate()) {
    generated_count++;
    SpliceTrajectory traj = opt_traj.value();

    EXPECT_EQ(traj.getStart(), start);
    EXPECT_EQ(traj.getEnd(), target);
    EXPECT_GT(traj.totalTime(), 0.0);
  }

  EXPECT_EQ(generated_count, 5);

  // Further calls return std::nullopt
  auto empty_opt = gen.generate();
  EXPECT_FALSE(empty_opt.has_value());
}

TEST_F(SpliceTrajectoryTest, GeneratorWithCachedLastChosenPoint) {
  std::mt19937 rng(42);

  vec2 start(10.0, 10.0);
  vec2 target(150.0, 150.0);
  vec2 cached_point(50.0, 60.0);

  SpliceTrajectoryGen::SpliceGenRequest req{
      .start = start,
      .target = target,
      .initial_vel = vec2(0.0, 0.0),
      .rotation = 0.0,
      .target_rotation = 0.0,
      .initial_ang_vel = 0.0,
      .last_chosen_intermediate_point = cached_point,
      .cutoff = 0.200,
      .start_time = 0.0,
      .random_gen = rng};

  SpliceTrajectoryGen gen(req);

  int count = 0;
  bool found_cached_point = false;

  while (auto opt_traj = gen.generate()) {
    count++;
    if (opt_traj->getIntermediateTarget() == cached_point) {
      found_cached_point = true;
    }
  }

  // 1 cached + 5 random = 6 candidates
  EXPECT_EQ(count, 6);
  EXPECT_TRUE(found_cached_point);
}
