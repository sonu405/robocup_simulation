#include "GameObject.h"
#include <memory>

#include "FieldCoordinates.h"
#include "GameConfig.h"
#include "LinearTrajectory.h"
#include "memory"

using glm::vec2;
using std::make_unique;

GameObject::GameObject(double sim_clock)
    : position(0.0f, 0.0f),
      size(1.0f, 1.0f),
      velocity(0.0f),
      ang_vel(0.0f),
      color(1.0f),
      charge(0.0f),
      rotation(0.0f),
      is_solid(false),
      Destroyed(false),
      lock(false),
      radius(12.5f),
      owner(nullptr),
      sticky(false),
      pass_through(false),
      sprite(),
      last_chosen_intermediate_target(std::nullopt),
      sim_clock(sim_clock) {
  trajectory = make_unique<LinearTrajectory>(
      LinearTrajectory(sim_clock, position, position, rotation, velocity, ang_vel, rotation));
}

GameObject::GameObject(double sim_clock, vec2 pos, vec2 size, Texture2D sprite, bool isLock,
                       glm::vec3 color, vec2 velocity)
    : position(pos),
      size(size),
      velocity(velocity),
      ang_vel(0.0f),
      color(color),
      rotation(0.0f),
      sprite(sprite),
      lock(isLock),
      charge(0.0f),
      is_solid(false),
      Destroyed(false),
      owner(nullptr),
      last_chosen_intermediate_target(std::nullopt),
      sim_clock(sim_clock) {
  trajectory = make_unique<LinearTrajectory>(
      LinearTrajectory(sim_clock, position, position, rotation, velocity, ang_vel, rotation));
}

GameObject::GameObject(double sim_clock, vec2 pos, float radius, vec2 velocity, Texture2D sprite,
                       bool isLock)
    : GameObject(sim_clock, pos, vec2(radius * 2.0f, radius * 2.0f), sprite, isLock,
                 glm::vec3(1.0f), velocity) {
  this->radius = radius;
  this->owner = nullptr;
  this->sticky = false;
  this->pass_through = false;
  this->last_chosen_intermediate_target = std::nullopt;
  this->ang_vel = 0.0f;

  trajectory = make_unique<LinearTrajectory>(
      LinearTrajectory(sim_clock, position, position, rotation, velocity, ang_vel, this->rotation));
}

void GameObject::Draw(SpriteRenderer& renderer) {
  renderer.DrawSprite(this->sprite, this->position, this->size, this->rotation,
                      this->color);
}

vec2 GameObject::Move(float dt, unsigned int window_width,
                      unsigned int window_length) {
  if (owner == nullptr) {
    // Apply friction (linear deceleration)
    float speed = glm::length(velocity);
    if (speed > 0.0f) {
      float drop = GameConfig::ball_friction * dt;
      float newSpeed = std::max(speed - drop, 0.0f);
      velocity = velocity * (newSpeed / speed);
    }

    position += velocity * dt;

    // Wall bounces with restitution — boundaries are the calibrated field borders
    const float bx = FieldCoordinates::BORDER_X_PX;
    const float by = FieldCoordinates::BORDER_Y_PX;
    if (position.x <= bx) {
      velocity.x = -velocity.x * GameConfig::ball_restitution;
      position.x = bx;
    } else if (position.x + size.x >= window_width - bx) {
      velocity.x = -velocity.x * GameConfig::ball_restitution;
      position.x = window_width - bx - size.x;
    }
    if (position.y <= by) {
      velocity.y = -velocity.y * GameConfig::ball_restitution;
      position.y = by;
    } else if (position.y + size.y >= window_length - by) {
      velocity.y = -velocity.y * GameConfig::ball_restitution;
      position.y = window_length - by - size.y;
    }
  }
  return position;
}

void GameObject::Reset(vec2 position, vec2 velocity) {
  this->position = position;
  this->velocity = velocity;
  this->owner = nullptr;
  this->sticky = false;
  this->pass_through = false;

  trajectory = make_unique<LinearTrajectory>(
      LinearTrajectory(sim_clock ,position, position, rotation, velocity, ang_vel, rotation));
}