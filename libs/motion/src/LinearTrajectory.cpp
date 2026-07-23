#include "LinearTrajectory.h"

using glm::vec2;

double LinearTrajectory::totalTime() const { return planar.totalTime(); }

vec2 LinearTrajectory::velocityAt(double t) const {
  t = t - start_time;  // t_elapsed
  return planar.velocityAt(t);
}

vec2 LinearTrajectory::positionAt(double t) const {
  t = t - start_time;  // t_elapsed
  return start_pos + planar.positionAt(t);
}

double LinearTrajectory::angVelocityAt(double t) const {
  t = t - start_time;  // t_elapsed
  return thetaDOF.velocityAt(t);
}

vec2 LinearTrajectory::getStart() const { return start_pos; }
vec2 LinearTrajectory::getEnd() const { return end_pos; }