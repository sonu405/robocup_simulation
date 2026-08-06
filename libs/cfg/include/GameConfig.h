#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#include <iostream>

/* TODO:  GameConfig
          Logs while starting things up in Game (Resource Load...) Error
   handling Namespaces: every lib, namespace itself same
*/
struct GameConfig {
  static constexpr float player_radius = 18.5f;
  static constexpr float player_velocity = 50.0f;
  static constexpr float player_rotation_velocity = 360.0f;
  static constexpr std::pair<float, float> initial_ball_velocity =
      std::pair<float, float>(150.0f, 150.0f);
  static constexpr float ball_radius = 12.5f;
  static constexpr float stuck_error = 2.0f;

  // SSL Ball Physics
  static constexpr float ball_friction = 150.0f;
  static constexpr float ball_restitution = 0.8f;

  static constexpr float obstacle_tolerance = 30.0f;

  // Motion Constraints

  static constexpr double robot_max_velocity = 400.0;
  static constexpr double robot_max_acceleration = 600.0;
  static constexpr double SpliceTrajectoryCutOff = 0.200; // 2ms

  static constexpr double robot_max_ang_velocity = 6.28;
  static constexpr double robot_max_ang_acceleration = 3.14;

  // Used for the Two Phase Ball Model's trajectory 
  // Use the below onces after calibrating in m/s the entire game.
  // DO NOT REMOVE THESE 
  // static constexpr double a_slide = -2.5;  // m/s^2
  // static constexpr double a_roll = -0.3;   // m/s^2

  // Testing values.
  static constexpr double ball_a_slide = -50;  // m/s^2
  static constexpr double ball_a_roll = -20;   // m/s^2

  static constexpr double REPLAN_HORIZON = 0.5; // only replan for collision handling in the next 500ms of the trajecetory
  static constexpr double robot_distance_margin = 0.5; // Tigers: 0.2

  static constexpr double MIN_BALL_CLEARANCE = 150.0f; // distance support robots should maintain from ball
  static constexpr double MIN_ROBOT_CLEARANCE = 100.0f; // distance support robots should maintain from ball
  static constexpr float CLEARANCE_STEP_SIZE = 50.0f; // glm takes float only

  static constexpr double ball_kick_speed = 120.0f;
};

#endif  // MOTION_CONFIG_H