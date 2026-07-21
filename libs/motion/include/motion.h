#ifndef MOTION_H
#define MOTION_H

#include "GameConfig.h"
#include "trajectory.h"

class Motion {
 public:
  static bool m_debug_mode;
  static void setDebugMode(bool mode) { m_debug_mode = mode; }

  struct Point {
    double x;
    double y;
  };

  struct MotionConstraints {
    double maxSpeed;
    double maxAcceleration;
    double maxDeceleration;
  };

  struct VelocityState {
    double vx;
    double vy;
    double vtheta;
  };

  struct GeneratedProfile {
    Synced2D planar;
    SingleDOF theta;
    glm::vec2 traj_start_world_pos;
    bool valid = false;
    double totalTime = 0;
  };

  Motion() = default;

  // Generates the motion profile
  GeneratedProfile generateProfile(Point start, Point end, double current_theta,
                                   VelocityState initial_velocity = {0.0, 0.0,
                                                                     0.0});

  // Get the velocity at time t for a generated profile
  VelocityState getVelocityState(const GeneratedProfile& profile, double t);

  glm::vec2 getPositionAt(const GeneratedProfile& p, double t);
 private:
  struct KinematicState {
    double velocity;
    double distance;
  };
};

#endif  // MOTION_H
