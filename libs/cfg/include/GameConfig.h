#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#include <iostream>

/* TODO:  GameConfig
          Logs while starting things up in Game (Resource Load...) Error
   handling Namespaces: every lib, namespace itself same

   All constants in this file are in SI units (meters, m/s, m/s², radians).
   For rendering, use FieldCoordinates::metersToPixels() to convert to pixels.
*/
struct GameConfig {
  // ---- Robot / Ball physical sizes (meters) --------------------------------
  // Robot chassis radius sourced from RobotWheelConfig::CHASSIS_RADIUS_M = 0.085 m
  static constexpr float player_radius = 0.054f;       // m  (= 54 mm, scaled to fit inner field)
  static constexpr float ball_radius   = 0.043f;       // m  (= 43 mm, standard SSL ball)

  // ---- Velocity / Rotation -------------------------------------------------
  static constexpr float player_velocity          = 1.5f;    // m/s  — manual control speed
  static constexpr float player_rotation_velocity = 360.0f;  // deg/s — unchanged (angular)

  // ---- Ball initial conditions ---------------------------------------------
  static constexpr std::pair<float, float> initial_ball_velocity =
      std::pair<float, float>(3.0f, 3.0f);  // m/s

  // ---- Collision / Sticking ------------------------------------------------
  static constexpr float stuck_error = 0.007f;  // m  (≈ 7 mm)

  // ---- SSL Ball Physics (Two-Phase Model, from ER-Force ETDP 2015) ---------
  // Real SSL values (previously commented out, now active after calibration)
  static constexpr double ball_a_slide = -2.5;   // m/s²  (sliding friction deceleration)
  static constexpr double ball_a_roll  = -0.3;   // m/s²  (rolling friction deceleration)

  static constexpr float ball_friction    = 1.5f;   // m/s² — legacy Move() friction (= ~ball_a_roll magnitude)
  static constexpr float ball_restitution = 0.8f;   // dimensionless

  // ---- Motion Constraints (meters / seconds) -------------------------------
  static constexpr double robot_max_velocity     = 4.0;    // m/s
  static constexpr double robot_max_acceleration = 6.0;    // m/s²

  static constexpr double SpliceTrajectoryCutOff = 0.200;  // s (2ms label is a typo — it's 200ms)

  static constexpr double robot_max_ang_velocity     = 6.28;   // rad/s
  static constexpr double robot_max_ang_acceleration = 3.14;   // rad/s²

  // ---- Path Planning / Clearance (meters) ----------------------------------
  static constexpr double obstacle_tolerance   = 0.10;   // m  (≈ 100 mm)
  static constexpr double REPLAN_HORIZON       = 0.5;    // s  (replan for collisions within next 500 ms)
  static constexpr double robot_distance_margin = 0.05;  // m  (Tigers: 0.2 → tighter for this field scale)

  static constexpr double MIN_BALL_CLEARANCE   = 0.50f;  // m  — support robots stay this far from ball
  static constexpr double MIN_ROBOT_CLEARANCE  = 0.30f;  // m  — robots stay this far from each other
  static constexpr float  CLEARANCE_STEP_SIZE  = 0.15f;  // m  — repulsion step size
};

#endif  // MOTION_CONFIG_H