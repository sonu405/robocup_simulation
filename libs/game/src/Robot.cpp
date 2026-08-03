
#include "Robot.h"
#include <cmath>
#include <optional>
#include <algorithm>

#include "BallTrajectory.h"
#include "LinearTrajectory.h"
#include "FieldCoordinates.h"
#include "SystemConstants.h"

using std::min;


// Helpers


void Robot::setTarget(vec2 current_target) {
  // Clamp all targets to field boundaries
  const float bx = FieldCoordinates::BORDER_X_PX;
  const float by = FieldCoordinates::BORDER_Y_PX;
  current_target.x = std::clamp(current_target.x, bx, static_cast<float>(SystemConstants::screen_width) - bx);
  current_target.y = std::clamp(current_target.y, by, static_cast<float>(SystemConstants::screen_height) - by);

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

        while (high - low > 0.005) { // 5ms of precision; Increase for lower computation
            double mid = (low + high)/2;

            double t_pos_mid = timeToPos(ballTraj->positionAt(sim_clock + mid));

            if (t_pos_mid <= mid) high = mid;
            else low = mid; 
        }

        return high;
    }
  }

//   vec2 ball_stop_pos = ballTraj->positionAt(sim_clock + t_stop);
//   double timeRobotTakes_ballStop = timeToPos(ball_stop_pos);

  return (t_stop < t_out) ? std::make_optional(t_stop) : std::nullopt;
}

double Robot::timeToPos(vec2 targetPos) {
    LinearTrajectory t(sim_clock, this->position, targetPos, 
    this->rotation, this->velocity, this->ang_vel, this->rotation);

    return t.totalTime();
}

void Robot::setState(RobotState state) {
    this->state = state;
}

RobotState Robot::getState() const {return this->state;}

void Robot::setTargetRotation(double target_rot) {
  this->curr_target_rotation = target_rot; 
}

double Robot::getTargetRotation() const {
  return this->curr_target_rotation;
}

vec2 Robot::getFaceDir() const {
  return vec2(cos(glm::radians(rotation)), sin(glm::radians(rotation)));
}