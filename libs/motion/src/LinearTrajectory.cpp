#include "LinearTrajectory.h"

using glm::vec2;

// Helper
double wrapAngle(double angle) {
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle <= -M_PI) angle += 2.0 * M_PI;
  return angle;
}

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

double LinearTrajectory::totalAngTime() const {return thetaDOF.totalTime();}


LinearTrajSegments LinearTrajectory::getSegments() const {
  return LinearTrajSegments {
    .xSegs = planar.segmentsX(),
    .ySegs = planar.segmentsY(),
    .wSegs = thetaDOF.segments()
  };
}