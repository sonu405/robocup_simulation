#pragma once
#include "GameObject.h"
#include "Robot.h"

using glm::vec2;
using glm::vec3;

class Ball: public GameObject {

public:
  Ball(double sim_clock, vec2 pos, glm::vec2 size, Texture2D sprite,
        bool isLock, vec3 color = glm::vec3(1.0f),
        vec2 velocity = vec2(0.0f, 0.0f))
      : GameObject(sim_clock, pos, size, sprite, isLock, color, velocity),
      is_held(false),
      ball_holder(nullptr)
         {}

  Ball(double sim_clock, vec2 pos, float radius, vec2 velocity,
        Texture2D sprite, bool isLock)
      : GameObject(sim_clock, pos, radius, velocity, sprite, isLock),
      is_held(false),
      ball_holder(nullptr)
         {}


    bool is_held;
    Robot* ball_holder;

};