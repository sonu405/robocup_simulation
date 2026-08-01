#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#include <iostream>
#include <utility>

#include "SystemConstants.h"

/* TODO:  GameConfig
          Logs while starting things up in Game (Resource Load...) Error
   handling Namespaces: every lib, namespace itself same
*/

// ---------------------------------------------------------------------------
// UNITS: everything below is real-world SI (meters, m/s, m/s^2, radians,
// radians/s) unless explicitly noted otherwise. Pixel values only exist at
// the render boundary (see GameObject::Draw) via
// SystemConstants::pixels_per_meter. Do not add new pixel-space constants
// here.
// ---------------------------------------------------------------------------
struct GameConfig {
  // NOTE: derived by dividing the old pixel values by pixels_per_meter to
  // preserve prior game feel. Real SSL robot chassis radius is 0.085m
  // (RobotWheelConfig::CHASSIS_RADIUS_M) and ball radius is ~0.0215m -
  // reconcile these against player_radius/ball_radius once you know your
  // actual robot's footprint; they currently do NOT match.
  static constexpr float player_radius = 0.2337f;
  static constexpr float player_velocity = 0.6316f;
  static constexpr float player_rotation_velocity = 360.0f;  // deg/s, not spatial - unchanged
  static constexpr std::pair<float, float> initial_ball_velocity =
      std::pair<float, float>(1.8947f, 1.8947f);
  static constexpr float ball_radius = 0.1579f;
  static constexpr float stuck_error = 0.0253f;

  // SSL Ball Physics
  static constexpr float ball_friction = 1.8947f;  // m/s^2 deceleration
  static constexpr float ball_restitution = 0.8f;  // dimensionless - unchanged

  static constexpr float obstacle_tolerance = 0.3789f;

  // Motion Constraints

  // NOTE: robot_max_acceleration below exceeds MotorConstants::a_limit
  // (4.0 m/s^2, see MotorConfig.h) - the real motors physically cannot hit
  // this. Clamp it to <= a_limit once you calibrate against real hardware,
  // or the planner will generate trajectories your robots can't follow.
  static constexpr double robot_max_velocity = 5.0526;      // m/s
  static constexpr double robot_max_acceleration = 5.0;  // m/s^2 (see NOTE above)
  static constexpr double SpliceTrajectoryCutOff = 0.200;   // seconds

  static constexpr double robot_max_ang_velocity = 6.28;      // rad/s - already SI
  static constexpr double robot_max_ang_acceleration = 3.14;  // rad/s^2 - already SI

  // Used for the Two Phase Ball Model's trajectory.
  // These were staged as the real calibrated values ("DO NOT REMOVE") -
  // now that the sim is in real units, they're live instead of the old
  // pixel-derived testing numbers.
  static constexpr double ball_a_slide = -2.5;  // m/s^2
  static constexpr double ball_a_roll = -0.3;   // m/s^2

  static constexpr double REPLAN_HORIZON = 5;  // seconds - unchanged
  static constexpr double robot_distance_margin =
      0.2;  // meters (Tigers: 0.2) - unchanged, already SI

  static constexpr double MIN_BALL_CLEARANCE =
      0.5;  // meters - distance support robots should maintain from ball
  static constexpr double MIN_ROBOT_CLEARANCE =
      0.32;  // meters - distance support robots should maintain from ball
  static constexpr float CLEARANCE_STEP_SIZE = 0.6316f;  // meters (glm takes float only)
};

#endif  // MOTION_CONFIG_H
