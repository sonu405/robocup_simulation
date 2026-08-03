#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#include <iostream>

/* TODO:  GameConfig
          Logs while starting things up in Game (Resource Load...) Error
   handling Namespaces: every lib, namespace itself same
*/

// All values are in millimeter.
struct GameConfig {
  static constexpr float player_radius = 90.0f;
  static constexpr float player_velocity = 2000.0f;
  static constexpr float player_rotation_velocity = 360.0f;
  static constexpr std::pair<float, float> initial_ball_velocity =
      std::pair<float, float>(0.0f, 0.0f);
  static constexpr float ball_radius = 21.5f;
  static constexpr float stuck_error = 2.0f;

  // SSL Ball Physics
  static constexpr float ball_friction = 150.0f;
  static constexpr float ball_restitution = 0.8f;

  static constexpr float obstacle_tolerance = 30.0f;

  // Motion Constraints

  static constexpr double robot_max_velocity = 3000.0;
  static constexpr double robot_max_acceleration = 3000.0;
  static constexpr double SpliceTrajectoryCutOff = 0.200;  // 2ms

  static constexpr double robot_max_ang_velocity = 6.28;
  static constexpr double robot_max_ang_acceleration = 3.14;

  // Used for the Two Phase Ball Model's trajectory
  // Use the below onces after calibrating in m/s the entire game.
  // DO NOT REMOVE THESE
  static constexpr double ball_a_slide = -2500;  // m/s^2  -2.5m/s2
  static constexpr double ball_a_roll = -300;    // m/s^2 -0.3m/s2

  // only replan for collision handling in the next 500ms of the trajecetory
  static constexpr double REPLAN_HORIZON = 0.5;
  static constexpr double robot_distance_margin = 200;  // Tigers: 0.2m

  // distance support robots should maintain from ball
  static constexpr double MIN_BALL_CLEARANCE = 500.0f;
  // distance support robots should maintain from other robots
  static constexpr double MIN_ROBOT_CLEARANCE = 300.0f;
  static constexpr float CLEARANCE_STEP_SIZE = 300.0f;  // glm takes float only
  static constexpr double BallShootVelocity = 500.0f;

  // real SSL Division A field ~9m x 6m
  static constexpr float field_width_mm = 9000.0f;
  static constexpr float field_height_mm = 6000.0f;
#warning tune this // tune to whatever window size you want
  static constexpr float pixels_per_mm = 0.12f;

};

#endif  // MOTION_CONFIG_H