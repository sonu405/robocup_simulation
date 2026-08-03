#pragma once

/*
To make sense of all the terminology and constants used, read the 2015 ER-Force
ETDP. The same paper is used by Tiger's Manheim as per thier 2022/2023 TDP to
impelment the following Two Phase Ball Trajectory in their simulation, Sumatra.
*/

#include "FieldCoordinates.h"
#include "GameConfig.h"
#include "ITrajectory.h"
#include "glm/detail/func_geometric.hpp"

using glm::vec2;

class BallTrajectory : public ITrajectory {
  static constexpr double a_slide = GameConfig::ball_a_slide * FieldCoordinates::PPM_X;
  static constexpr double a_roll = GameConfig::ball_a_roll * FieldCoordinates::PPM_X;  // px/s^2


  // ration between V_switch and V_shoot;
  // ER-Force = 0.6; FU-Figheters: 5/7
  static constexpr double c_switch = 0.6;

  vec2 kick_pos;
  double v_shoot;
  vec2 kick_dir;

  double v_switch;
  double t_switch_at_shoot;

  double t_shoot;  // global clock tracking
  double ball_radius;

  float speedAt(double t) const;
  float distanceAt(double t) const;

 public:
  /*
  The initital speed of the ball, v_shoot must be tracked by SSL Vision.
  */
  BallTrajectory(double t_shoot, double v_shoot, vec2 kick_pos, vec2 kick_dir,
                 double ball_radius)
      : t_shoot(t_shoot),
        v_shoot(v_shoot),
        kick_pos(kick_pos),
        ball_radius(ball_radius) {
    // Assuming that the t_current = 0,

    this->v_switch =
        c_switch * v_shoot;  // Velocity at the start of roll phase;
    this->kick_dir = glm::normalize(kick_dir);

    // setting v_current = v_shoot gives us the time at the switch point when
    // the ball goes from sliding to the rolling state.
    this->t_switch_at_shoot = (v_switch - v_shoot) / a_slide;
  }
  double totalTime() const;
  vec2 velocityAt(double t) const;
  vec2 positionAt(double t) const;
  double angVelocityAt(double t) const;
  vec2 getStart() const;
  vec2 getEnd() const;
  double ballRollTime(vec2 target, vec2 curr_vel, vec2 curr_pos) const;
  double remStopTime(double sim_clock) const;
  double totalAngTime() const override; 
};
