
#pragma once
#include <glm/vec2.hpp>

#include "ITrajectory.h"
#include "trajectory.h"

using glm::vec2;

class LinearTrajectory : public ITrajectory {
  glm::vec2 start;
  glm::vec2 end;

  Synced2D planar;
  SingleDOF thetaDOF;

 public:
  LinearTrajectory(vec2 start, vec2 target, double current_theta,
                   vec2 initial_vel, double initial_ang_vel) {
    this->start = start;
    this->end = target;

    planar = Synced2D(start, end, initial_vel, GameConfig::robot_max_velocity,
                      GameConfig::robot_max_acceleration);

    #warning TODO: Handle theta later as well;
    double targetTheta = 45;
    thetaDOF = SingleDOF(current_theta, targetTheta, initial_ang_vel,
                         GameConfig::robot_max_ang_velocity,
                         GameConfig::robot_max_ang_acceleration);
  }

  double totalTime() const override;

  vec2 velocityAt(double t) const override;

  vec2 positionAt(double t) const override; 

  double angVelocityAt(double t) const override; 

  vec2 getStart() const override; 
  vec2 getEnd() const override; 
};