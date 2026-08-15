#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#include <iostream>

/* TODO:  GameConfig
          Logs while starting things up in Game (Resource Load...) Error
   handling Namespaces: every lib, namespace itself same
*/
struct GameConfig {
  static constexpr float player_radius = 0.19f;
  static constexpr float player_velocity = 1.0f;
  static constexpr float player_rotation_velocity = 360.0f;
  static constexpr std::pair<float, float> initial_ball_velocity =
      std::pair<float, float>(1.5f, 1.5f);
  static constexpr float ball_radius = 0.0215f; // 21.5 millimeters
  static constexpr float stuck_error = 0.02f;
  // SSL Ball Physics
  static constexpr float ball_friction = 1.5f;
  static constexpr float ball_restitution = 0.8f;
  static constexpr float obstacle_tolerance = 0.3f;
  // Motion Constraints
  static constexpr double robot_max_velocity = 3.0; // m
  static constexpr double robot_max_acceleration = 5.0; // m/s^2
  static constexpr double SpliceTrajectoryCutOff = 0.200; // 2ms
  static constexpr double robot_max_ang_velocity = 6.28;
  static constexpr double robot_max_ang_acceleration = 3.14;
  // Used for the Two Phase Ball Model's trajectory 
  static constexpr double ball_a_slide = -2.5;  // m/s^2
  static constexpr double ball_a_roll = -0.3;   // m/s^2
  static constexpr double REPLAN_HORIZON = 0.5; // only replan for collision handling in the next 500ms of the trajecetory
  static constexpr double robot_distance_margin = 0.5; // Tigers: 0.2
  static constexpr double MIN_BALL_CLEARANCE = 1.5;
  static constexpr double MIN_ROBOT_CLEARANCE = 1.0;
  static constexpr float CLEARANCE_STEP_SIZE = 0.5f;
};

#endif  // MOTION_CONFIG_H