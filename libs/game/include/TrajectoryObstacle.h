

#pragma once

#include "ITrajectory.h"
class TrajectoryObstacle {
public:
    ITrajectory *trajectory;
    double radius;
    double current_segment_time;

    TrajectoryObstacle(ITrajectory* trajectory, double radius, double current_segment_time):
    trajectory(trajectory), radius(radius), current_segment_time(current_segment_time) {

    }
};