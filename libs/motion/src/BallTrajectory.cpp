
#include "BallTrajectory.h"

#include <algorithm>
#include <limits>
#include "ITrajectory.h"
#include "glm/detail/func_geometric.hpp"


double choose_root(double t1, double t2);

float BallTrajectory::distanceAt(double t) const {
  if (t < t_switch_at_shoot) {
    return v_shoot * t + 0.5 * a_slide * t * t;
  }

  float d_switch = v_shoot * t_switch_at_shoot + 0.5 * a_slide * t_switch_at_shoot * t_switch_at_shoot;
  float t_in_roll = t - t_switch_at_shoot;

  // clamping the rolling time calc if the ball has stopped
  float t_roll_stop = -v_switch / a_roll;
  if (t_in_roll > t_roll_stop) t_in_roll = t_roll_stop;

  float d_in_roll = v_switch * t_in_roll + 0.5 * a_roll * t_in_roll * t_in_roll;
  return d_switch + d_in_roll;
}

/*
This specifically gives the time the ball take to reach reach a target from a certain
state of velocity after being kicked, thus this can be called at any point 
and not necessarily when the ball is shot.
*/
double BallTrajectory::ballRollTime(vec2 target, vec2 curr_vel, vec2 curr_pos) const {
  double dist = glm::length(curr_pos - target); 
  double v_curr = glm::length(curr_vel); 

  double t_switch = (v_switch - v_curr) / a_slide; 

  if (v_curr < v_switch) {
    // solving 0.5 * a_roll * t^2 + v_current * t - d = 0 for t
    double coeffa = 0.5 * a_roll; 
    double discriminant = v_curr * v_curr - 4 * coeffa * (- dist);
    if (discriminant < 0.0f) return std::numeric_limits<double>::infinity();
    double sqrt_disc = sqrt(discriminant);

    double t1 = (- v_curr +  sqrt_disc)   / (2  *  coeffa);
    double t2 = (- v_curr -  sqrt_disc)   / (2  *  coeffa);

    return choose_root(t1, t2);
  }

  float d_switch = v_curr * t_switch + 0.5 * a_slide * t_switch * t_switch;

  if (dist < d_switch) {
    double coeffa = 0.5 * a_slide; 
    double discriminant = v_curr * v_curr - 4 * coeffa * (- dist);
    if (discriminant < 0.0f) return std::numeric_limits<double>::infinity();
    double sqrt_disc = sqrt(discriminant);

    double t1 = (- v_curr +  sqrt_disc)   / (2  *  coeffa);
    double t2 = (- v_curr -  sqrt_disc)   / (2  *  coeffa);

    return choose_root(t1, t2);
  }

  double coeffa = 0.5 * a_roll; 
  double discriminant = v_switch * v_switch - 4 * coeffa * (- (dist - d_switch));
  if (discriminant < 0.0f) return std::numeric_limits<double>::infinity();
  double sqrt_disc = sqrt(discriminant);

  double t1 = (- v_switch +  sqrt_disc)   / (2  *  coeffa);
  double t2 = (- v_switch -  sqrt_disc)   / (2  *  coeffa);

  return t_switch + choose_root(t1, t2);
}

float BallTrajectory::speedAt(double t) const {
  if (t < t_switch_at_shoot) {
    return v_shoot + a_slide * t;
  }

  float v_f = v_switch + a_roll * (t - t_switch_at_shoot);
  return std::max(v_f, 0.0f);
}

double BallTrajectory::totalTime() const {
  float t_roll_stop = -v_switch / a_roll;

  return t_switch_at_shoot + t_roll_stop;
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

  if (t < t_switch_at_shoot) {
    return omega_switch * (t / t_switch_at_shoot);   // linear ramp, hits the right value at t_switch
  } else {
    return speedAt(t) / ball_radius;          // exact, rolling condition
  }
}

vec2 BallTrajectory::getStart() const { return kick_pos; }
vec2 BallTrajectory::getEnd() const { return positionAt(t_shoot + totalTime()); }

double choose_root(double t1, double t2) {
  if (t1 >= 0 && t2 >= 0) return std::min(t1, t2);
  if (t1 >= 0) return t1;
  return t2;
}

double BallTrajectory::remStopTime(double sim_clock) const {
  // std::cout << "t_shoot: " << t_shoot << "\r\n total_time: " << totalTime() << "\r\n sim_clock: " << sim_clock << "\r\n";
  double rem_time = t_shoot + totalTime() - sim_clock;
  return std::max(rem_time, 0.0);
}

#warning fix this;
double BallTrajectory::totalAngTime() const {
  return 0.0;
}