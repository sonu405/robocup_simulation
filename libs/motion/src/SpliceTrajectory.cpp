#include "SpliceTrajectory.h"

#include <optional>
#include <random>
#include <vector>

#include "GameConfig.h"
#include "glm/detail/func_geometric.hpp"
#include "glm/detail/type_vec.hpp"
#include "trajectory.h"

using glm::vec2;

vec2 SpliceTrajectory::positionAt(double t) const {
  t = t - start_time; // elapsed time

  if (t < cutoff) {
    return seg1_start + seg1.positionAt(t);
  }

  // t - cutoff -> becasue seg2 wourld run from say 200 to total time, so its
  // t (say 10) is (210 - 200).
  return seg2_start + seg2.positionAt(std::min(t - cutoff, seg2.totalTime()));
}

vec2 SpliceTrajectory::velocityAt(double t) const {
  t = t - start_time; // elapsed time

  if (t < cutoff) {
    return seg1.velocityAt(t);
  }

  return seg2.velocityAt(std::min(t - cutoff, seg2.totalTime()));
}

double SpliceTrajectory::totalTime() const { return cutoff + seg2.totalTime(); }

// SPLICE TRAJECTORY GENERATOR

vec2 SpliceTrajectoryGen::sample_intermediate_target(glm::vec2 start,
                                                     glm::vec2 target) {
  vec2 dist = target - start;
  float dist_len = glm::length(dist);

  // TODO: witout this, our full break in case of no viable splice trjectory fails.
  // Below line is claude suggested so look into it.
  if (dist_len < 1e-4f) return start;


  vec2 dist_unit = dist / (glm::length(dist));
  vec2 perp(-dist_unit.y, dist_unit.x);  // perpendicular of dist unit vector

  std::uniform_real_distribution<double> along_dist(0.0, glm::length(dist));
  std::uniform_real_distribution<float> lateral_dist(-MAX_OFFSET, MAX_OFFSET);

  float along = along_dist(gen);
  float lateral = lateral_dist(gen);

  vec2 candidate = start + dist_unit * along + perp * lateral;

  // Clamp intermediate target to field boundaries
  const float bx = FieldCoordinates::BORDER_X_PX;
  const float by = FieldCoordinates::BORDER_Y_PX;
  candidate.x = std::clamp(candidate.x, bx, static_cast<float>(SystemConstants::screen_width) - bx);
  candidate.y = std::clamp(candidate.y, by, static_cast<float>(SystemConstants::screen_height) - by);

  return candidate;
}

std::optional<SpliceTrajectory> SpliceTrajectoryGen::generate() {
  if (this->intermediate_targets.empty()) return std::nullopt;

  vec2 inter_target = intermediate_targets.front();
  intermediate_targets.pop_front();

  // Generate the spliced trajectory
  Synced2D seg1(req.start, inter_target, req.initial_vel);

  double actual_cutoff = seg1.totalTime();
  vec2 seg2_initial_pos = req.start + seg1.positionAt(actual_cutoff);
  Synced2D seg2(seg2_initial_pos, req.target, seg1.velocityAt(actual_cutoff));

  SingleDOF thetaDOF(req.rotation, req.target_rotation, req.initial_ang_vel, 
  GameConfig::robot_max_ang_velocity, GameConfig::robot_max_ang_acceleration);

  return SpliceTrajectory(seg1, seg2, req.start_time, req.start, req.target, thetaDOF, inter_target, actual_cutoff);
}

vec2 SpliceTrajectory::getStart() const { return seg1_start; }
vec2 SpliceTrajectory::getEnd() const { return end; }

double SpliceTrajectory::angVelocityAt(double t) const {
  t = t - start_time; // elapsed time
  return thetaDOF.velocityAt(t);
}

glm::vec2 SpliceTrajectory::getIntermediateTarget() const {
  return this->intermediate_target; 
}

double SpliceTrajectory::totalAngTime() const {return thetaDOF.totalTime();}