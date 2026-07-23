
#include "BallTrajectory.h"

#include <algorithm>
#include "ITrajectory.h"

float BallTrajectory::distanceAt(double t) const {
  if (t < t_switch) {
    return v_shoot * t + 0.5 * a_slide * t * t;
  }

  float d_switch = v_shoot * t_switch + 0.5 * a_slide * t_switch * t_switch;
  float t_in_roll = t - t_switch;

  // clamping the rolling time calc if the ball has stopped
  float t_roll_stop = -v_switch / a_roll;
  if (t_in_roll > t_roll_stop) t_in_roll = t_roll_stop;

  float d_in_roll = v_switch * t_in_roll + 0.5 * a_roll * t_in_roll * t_in_roll;
  return d_switch + d_in_roll;
}

float BallTrajectory::speedAt(double t) const {
  if (t < t_switch) {
    return v_shoot + a_slide * t;
  }

  float v_f = v_switch + a_roll * (t - t_switch);
  return std::max(v_f, 0.0f);
}

double BallTrajectory::totalTime() const {
  float t_roll_stop = -v_switch / a_roll;

  return t_switch + t_roll_stop;
}

vec2 BallTrajectory::velocityAt(double t) const {
  t = t - t_shoot;  // t_elapsed

  if (t < 0.0) t = 0.0;

  return kick_dir * speedAt(t);
}
vec2 BallTrajectory::positionAt(double t) const {
  t = t - t_shoot;  // t_elapsed

  if (t < 0.0) t = 0.0;

  return kick_pos + kick_dir * distanceAt(t);
}

double BallTrajectory::angVelocityAt(double t) const {
  // Given by claude based on paper calculation; 
  t = t - t_shoot;  // t_elapsed

  if (t < 0.0) t = 0.0;

  double v_switch = c_switch * v_shoot;
  double omega_switch = v_switch / ball_radius;

  if (t < t_switch) {
    return omega_switch * (t / t_switch);   // linear ramp, hits the right value at t_switch
  } else {
    return speedAt(t) / ball_radius;          // exact, rolling condition
  }
}

vec2 BallTrajectory::getStart() const { return kick_pos; }
vec2 BallTrajectory::getEnd() const { return positionAt(t_shoot + totalTime()); }