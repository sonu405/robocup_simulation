#ifndef ROBOT_WHEEL_CONFIG_H
#define ROBOT_WHEEL_CONFIG_H

#include <array>
#include <cmath>

#include "MotorConfig.h"
#include "OmniKinematics.h"

/*

Wheels CCW from head

phi, gamma
1:
59, 329
2:
135, 45
3:
225, 315
4:
301, 31


phi - Wheel position angle: measured at the chassis
centre from the global +x-axis to the radius line R.

gamma - Rolling direction angle: measured at the wheel
centre from the +x-direction to the active rolling vector
n (perpendicular to the motor axle)
*/

constexpr double deg2rad(double deg) { return deg * M_PI / 180.0; }

struct RobotWheelConfig {
  // R
  static constexpr double CHASSIS_RADIUS_M = 0.085;

  static constexpr double WHEEL_RADIUS_M = MotorConstants::wheel_radius_m;

  static constexpr std::array<WheelConfig, SystemConstants::num_drive_motors> configs = {{
      // CCW, 1 to 4
      {CHASSIS_RADIUS_M, deg2rad(59.0), deg2rad(329.0), WHEEL_RADIUS_M},
      {CHASSIS_RADIUS_M, deg2rad(135.0), deg2rad(45.0), WHEEL_RADIUS_M},
      {CHASSIS_RADIUS_M, deg2rad(225.0), deg2rad(315.0), WHEEL_RADIUS_M},
      {CHASSIS_RADIUS_M, deg2rad(301.0), deg2rad(31.0), WHEEL_RADIUS_M},
  }};
};

#endif  // ROBOT_WHEEL_CONFIG_H
