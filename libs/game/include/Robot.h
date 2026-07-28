#pragma once

#include "GameObject.h"

using glm::vec2;
using glm::vec3;
using std::optional;

enum class RobotState { GrabbingBall, ReceivingBall, Idle, Kicking, ApproachingStationaryBall, Supporter };

class Robot : public GameObject {
  vec2 current_target;
  double last_replan_time = 0.0;
  RobotState state;
  // vec2 face_dir;
  double curr_target_rotation;

 public:
  // temporary for debugging
  double last_kick_time = -1000.0;  // init far in the past so first kick isn't blocked

  Robot(double sim_clock, vec2 pos, glm::vec2 size, Texture2D sprite,
        bool isLock, vec3 color = glm::vec3(1.0f),
        vec2 velocity = vec2(0.0f, 0.0f))
      : GameObject(sim_clock, pos, size, sprite, isLock, color, velocity),
        current_target(pos),
        state(RobotState::Idle),
        // face_dir(vec2(1.0, 1.0)),
        curr_target_rotation(rotation) 
         {}

  Robot(double sim_clock, vec2 pos, float radius, vec2 velocity,
        Texture2D sprite, bool isLock)
      : GameObject(sim_clock, pos, radius, velocity, sprite, isLock),
        current_target(pos),
        state(RobotState::Idle),
        // face_dir(vec2(1.0, 1.0)),
        curr_target_rotation(rotation) 
         {}

  void setTarget(vec2 current_target);
  vec2 getTarget();
  double getLastReplanTime() const;
  void setLastReplanTime(double last_replan_time);

  optional<double> timeToInterceptBall(GameObject* ball_obj);
  double timeToPos(vec2 pos);

  void setState(RobotState state);
  RobotState getState() const;

  void setTargetRotation(double target_rot); 
  double getTargetRotation() const;

  vec2 getFaceDir() const;
};