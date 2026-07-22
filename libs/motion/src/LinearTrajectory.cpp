#include "LinearTrajectory.h"

using glm::vec2;

double LinearTrajectory::totalTime() const { return planar.totalTime(); }

vec2 LinearTrajectory::velocityAt(double t) const { return planar.velocityAt(t); }

vec2 LinearTrajectory::positionAt(double t) const { return start + planar.positionAt(t); }

double LinearTrajectory::angVelocityAt(double t) const { return thetaDOF.velocityAt(t); }

vec2 LinearTrajectory::getStart() const { return start; }
vec2 LinearTrajectory::getEnd() const { return end; }