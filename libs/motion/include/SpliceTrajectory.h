#pragma once

#include <algorithm>
#include <optional>
#include <queue>
#include <random>

#include "FieldCoordinates.h"
#include "GameConfig.h"
#include "ITrajectory.h"
#include "glm/vec2.hpp"
#include "trajectory.h"

using glm::vec2;

// Splice Trajectory
// 1. Generate 5 random points + last frame's cached intermediate target and
// sort them by angle betweeen current -> target and current -> candidate,
// smallest first
// - For each candidate, in that sorted order: Build the two-part
// trajectory: (current→candidate, truncated at 200ms) +
// (200ms-cutoff-state→final target). Run the full collision check (dynamic
// time-stepping) across this combined trajectory. If collision-free →
// accept this, stop, cache this candidate as "last chosen" for next frame,
// done.
//   If all 6 candidates fail → fallback: generate a trajectory that just
//   targets the
// robot's current position (effectively commands it to slow to a stop), so
// next frame gets a fresh attempt with a new random set.


class SpliceTrajectory : public ITrajectory {
  Synced2D seg1;
  Synced2D seg2;
  SingleDOF thetaDOF;

  vec2 seg1_start;
  vec2 seg2_start;

  vec2 end;
  double cutoff;

  vec2 intermediate_target;

  double start_time;

 public:
  SpliceTrajectory(Synced2D& seg1, Synced2D& seg2, double start_time,
                   glm::vec2 start, glm::vec2 end, SingleDOF thetaDOF,
                   vec2 intermediate_target,
                   double cutoff = GameConfig::SpliceTrajectoryCutOff)
      : seg1(seg1),
        seg2(seg2),
        thetaDOF(thetaDOF),
        intermediate_target(intermediate_target),
        cutoff(cutoff),
        start_time(start_time) {
    seg1_start = start;
    // TODO: remove and instead bring from Generator as it already computes this
    seg2_start = start + seg1.positionAt(cutoff);
    this->end = end;
  }

  // Returns world position
  vec2 positionAt(double t) const override;
  vec2 velocityAt(double t) const override;

  vec2 getStart() const override;
  vec2 getEnd() const override;
  double totalTime() const override;

  double angVelocityAt(double t) const override;
  vec2 getIntermediateTarget() const;
  double totalAngTime() const override; 
};

class SpliceTrajectoryGen {
  // player_radius is in meters — convert to pixels for lateral sampling offset
  const float MAX_OFFSET = FieldCoordinates::radiusToPixels(GameConfig::player_radius) * 8.0f;


  // We generate the intermediate points so that they are perp to some
  // point on the straight line at some multiples of radii of the robot.
  glm::vec2 sample_intermediate_target(glm::vec2 start, glm::vec2 target);

 public:
  struct SpliceGenRequest {
    glm::vec2 start;
    glm::vec2 target;
    glm::vec2 initial_vel;
    double rotation;
    double target_rotation;
    double initial_ang_vel;
    std::optional<glm::vec2> last_chosen_intermediate_point;
    double cutoff = GameConfig::SpliceTrajectoryCutOff;
    double start_time;  // global sim clock time
    std::mt19937& random_gen;
  };

  std::mt19937& gen;
  SpliceGenRequest req;

  std::deque<glm::vec2> intermediate_targets;

  SpliceTrajectoryGen(SpliceGenRequest& req) : req(req), gen(req.random_gen) {
    // Generate 20 random points between start and target for intermediate
    // points.
    if (req.last_chosen_intermediate_point) {
      intermediate_targets.push_back(
          req.last_chosen_intermediate_point.value());
    }

    for (int i = 0; i < 20; i++) {
      intermediate_targets.push_back(
          sample_intermediate_target(req.start, req.target));
    }

    // sorting based on angle between
    // ray1: current -> target
    // ray2: intermediate -> target
    std::sort(
        intermediate_targets.begin(), intermediate_targets.end(),
        [&](const glm::vec2& a, const glm::vec2& b) {
          glm::vec2 start_to_intermediateA = glm::normalize(a - req.start);
          glm::vec2 start_to_targetA = glm::normalize(a - req.target);
          float dotA = glm::dot(start_to_intermediateA, start_to_targetA);

          glm::vec2 start_to_intermediateB = glm::normalize(b - req.start);
          glm::vec2 start_to_targetB = glm::normalize(b - req.target);
          float dotB = glm::dot(start_to_intermediateB, start_to_targetB);

          // clamp between 0 to pi rads
          double angleA = std::acos(std::clamp(dotA, -1.0f, 1.0f));
          double angleB = std::acos(std::clamp(dotB, -1.0f, 1.0f));

          return angleA < angleB;
        });
  }

  std::optional<SpliceTrajectory> generate();
};
