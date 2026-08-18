
#pragma once
#include <glm/vec2.hpp>
#include <span>

#include "ITrajectory.h"
#include "trajectory.h"

using glm::vec2;
using std::vector;

#warning fix this and look more into this.
double wrapAngle(double angle);

struct LinearTrajSegments {
  int dir_signX;
  int dir_signY;
  int dir_signW;
  std::span<const Segment> xSegs;
  std::span<const Segment> ySegs;
  std::span<const Segment> wSegs;
};

class LinearTrajectory : public ITrajectory {
  glm::vec2 start_pos;
  glm::vec2 end_pos;

  Synced2D planar;
  SingleDOF thetaDOF;

  double start_time;  // global time, whne the trajectory started.
 public:
  LinearTrajectory(double start_time, vec2 start_pos, vec2 target, double current_theta,
                   vec2 initial_vel, double initial_ang_vel, double targetTheta) {
    this->start_pos = start_pos;
    this->end_pos = target;
    this->start_time = start_time;

    planar = Synced2D(start_pos, end_pos, initial_vel, GameConfig::robot_max_velocity,
                      GameConfig::robot_max_acceleration);

    double delta = wrapAngle(targetTheta - current_theta);
    double wrappedTarget = current_theta + delta;
    thetaDOF =
        SingleDOF(current_theta, wrappedTarget, initial_ang_vel,
                  GameConfig::robot_max_ang_velocity, GameConfig::robot_max_ang_acceleration);
  }

  double totalTime() const override;

  vec2 velocityAt(double t) const override;

  vec2 positionAt(double t) const override;

  double angVelocityAt(double t) const override;

  vec2 getStart() const override;
  vec2 getEnd() const override;

  double totalAngTime() const override;
  LinearTrajSegments getSegments() const;
};