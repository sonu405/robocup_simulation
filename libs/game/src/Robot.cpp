
#include "Robot.h"


void Robot::setTarget(vec2 current_target) {
    this->current_target = current_target;
}

vec2 Robot::getTarget() {
    return current_target;
}

double Robot::getLastReplanTime() const { return last_replan_time; }
void Robot::setLastReplanTime(double last_replan_time) {
this->last_replan_time = last_replan_time;
}