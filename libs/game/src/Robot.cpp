
#include "Robot.h"

#include <cmath>
#include <optional>

#include "BallTrajectory.h"
#include "GameConfig.h"
#include "LinearTrajectory.h"
#include "glm/detail/func_geometric.hpp"
#include "trajectory.h"

using std::min;

// Helpers

void Robot::setTarget(vec2 current_target) {
  this->current_target = current_target;
}

vec2 Robot::getTarget() { return current_target; }

double Robot::getLastReplanTime() const { return last_replan_time; }
void Robot::setLastReplanTime(double last_replan_time) {
  this->last_replan_time = last_replan_time;
}

/*
Upper bound for sampling:
    1. t_stop -> time for ball to reach a complete stop.
    2. t_out  -> time until the ball will cross a border of the field.

*/
// Returns the earliest time in ball's trajectory (relative to sim_clock) at
// which the robot can intercept the ball.  TODO: Add the offset to each of the
// (ballTraj->positionAt(sim_clock + t)) to account for the fact that the robot
// catches the ball with with its dribbler and not its midpoint.
optional<double> Robot::timeToInterceptBall(GameObject* ball_obj) {
  auto* ballTraj = dynamic_cast<BallTrajectory*>(ball_obj->trajectory.get());

  double t_stop = ballTraj->remStopTime(sim_clock);
#warning set the target correctly.
  double t_out = ballTraj->ballRollTime(vec2(10000, 1000), ball_obj->velocity,
                                        ball_obj->position);

  double t_max = min(t_stop, t_out);

  // TODO: tune the sampling interval -- currently 50ms ;
  double dt = 0.05;
  for (double t = 0; t < t_max; t += dt) {
    // time robot take to reach position of ball at t1
    double t1 = timeToPos(ballTraj->positionAt(sim_clock + t));

    // time robot take to reach position of ball at t + 1
    double t2 = timeToPos(ballTraj->positionAt(sim_clock + t + dt));

    // sim_clock + timeRobotTakeForReachingT <= sim_clock + ballAtt
    if (t1 >= t && t2 < (t + dt)) {
      // In this interval, we do binary search to find the exact time.

      double low = t;
      double high = t + dt;

      while (high - low >
             0.005) {  // 5ms of precision; Increase for lower computation
        double mid = (low + high) / 2;

        double t_pos_mid = timeToPos(ballTraj->positionAt(sim_clock + mid));

        if (t_pos_mid <= mid)
          high = mid;
        else
          low = mid;
      }

      return high;
    }
  }

  //   vec2 ball_stop_pos = ballTraj->positionAt(sim_clock + t_stop);
  //   double timeRobotTakes_ballStop = timeToPos(ball_stop_pos);

  return (t_stop < t_out) ? std::make_optional(t_stop) : std::nullopt;
}

double Robot::timeToPos(vec2 targetPos) {
  LinearTrajectory t(sim_clock, this->position, targetPos, this->rotation,
                     this->velocity, this->ang_vel, this->rotation);

  return t.totalTime();
}

void Robot::setState(RobotState state) { this->state = state; }

RobotState Robot::getState() const { return this->state; }

void Robot::setTargetRotation(double target_rot) {
  this->curr_target_rotation = target_rot;
}

double Robot::getTargetRotation() const { return this->curr_target_rotation; }

vec2 Robot::getFaceDir() const {
  return vec2(cos(glm::radians(rotation)), sin(glm::radians(rotation)));
}

int Robot::id() const { return _id; }

Robot::ReachablityCircle Robot::receiverReachabilityCircle(double pass_duration) {

  vec2 nRobot = (glm::length(velocity) > 1e-6)
      ? glm::normalize(velocity)
      : glm::normalize(current_target - position);  

  double speed_along_axis = glm::dot(velocity, nRobot);

  // Note, SingleDOF doesn't take global times in positionAt unlike the rest of
  // our postionAt functions.
  float f_plus = SingleDOF::FromDuration(speed_along_axis, pass_duration,
                                          GameConfig::robot_max_velocity,
                                          GameConfig::robot_max_acceleration)
                      .positionAt(pass_duration);

  float f_minus = -SingleDOF::FromDuration(-speed_along_axis, pass_duration,
                                          GameConfig::robot_max_velocity,
                                          GameConfig::robot_max_acceleration)
                      .positionAt(pass_duration);

  float r_dyn = std::abs(f_plus - f_minus) / 2;

  double reachablity_circle_radius = this->radius + r_dyn;


  vec2 reachablity_circle_centre = position + ((f_minus + r_dyn) * nRobot);

  return Robot::ReachablityCircle {
    .centre = reachablity_circle_centre, 
    .radius = reachablity_circle_radius
  };
}