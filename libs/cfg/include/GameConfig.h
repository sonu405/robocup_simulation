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

  // remove these extras
  static constexpr double robot_max_velocity = 300.0;
  static constexpr double robot_max_acceleration = 400.0;
  static constexpr double SpliceTrajectoryCutOff = 200.0;

  static constexpr double robot_max_ang_velocity = 6.28;
  static constexpr double robot_max_ang_acceleration = 3.14;
};

#endif  // MOTION_CONFIG_H