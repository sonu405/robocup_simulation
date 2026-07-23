

#pragma once

#include "ITrajectory.h"
class TrajectoryObstacle {
public:
    ITrajectory *trajectory;
    double radius;

    TrajectoryObstacle(ITrajectory* trajectory, double radius):
    trajectory(trajectory), radius(radius) {

    }
};