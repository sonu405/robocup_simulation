#include "GameObject.h"
#include <memory>

#include "GameConfig.h"
#include "LinearTrajectory.h"
#include "SystemConstants.h"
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
  // renderer.DrawSprite(this->sprite, this->position, this->size, this->rotation,
  // position/size are stored in meters everywhere else in the sim; the
  // renderer's ortho projection is in screen pixels, so convert right here,
  // at the last possible moment, rather than anywhere upstream.
  glm::vec2 pixel_pos = this->position * static_cast<float>(SystemConstants::pixels_per_meter);
  glm::vec2 pixel_size = this->size * static_cast<float>(SystemConstants::pixels_per_meter);
  renderer.DrawSprite(this->sprite, pixel_pos, pixel_size, this->rotation,
     this->color);
}

vec2 GameObject::Move(float dt, unsigned int window_width,
                      unsigned int window_length) {
  // window_width/window_length are accepted for signature compatibility but
  // unused: field bounds are now taken from SystemConstants (meters), which
  // is the single source of truth for how big the real/simulated field is.
  (void)window_width;
  (void)window_length;

  // TODO: these margins (was 45px/30px) are placeholders converted at
  // SystemConstants::pixels_per_meter - replace with your field's real wall
  // clearance once known.
  static constexpr float margin_x = 0.5684f;  // meters (was 45.0f px)
  static constexpr float margin_y = 0.3789f;  // meters (was 30.0f px)
  static constexpr float field_w = static_cast<float>(SystemConstants::field_width_m);
  static constexpr float field_h = static_cast<float>(SystemConstants::field_height_m);

  if (owner == nullptr) {
    // Apply friction (linear deceleration)
    float speed = glm::length(velocity);
    if (speed > 0.0f) {
      float drop = GameConfig::ball_friction * dt;
      float newSpeed = std::max(speed - drop, 0.0f);
      velocity = velocity * (newSpeed / speed);
    }

    position += velocity * dt;

    // // Wall bounces with restitution
    // if (position.x <= 45.0f) {
    //   velocity.x = -velocity.x * GameConfig::ball_restitution;
    //   position.x = 45.0f;
    // } else if (position.x + size.x >= window_width - 45.0f) {
    //   velocity.x = -velocity.x * GameConfig::ball_restitution;
    //   position.x = window_width - 45.0f - size.x;
    // }
    // if (position.y <= 30.0f) {
    //   velocity.y = -velocity.y * GameConfig::ball_restitution;
    //   position.y = 30.0f;
    // } else if (position.y + size.y >= window_length - 30.0f) {
    //   velocity.y = -velocity.y * GameConfig::ball_restitution;
    //   position.y = window_length - 30.0f - size.y;
    // }
    if (position.x <= margin_x) {
      velocity.x = -velocity.x * GameConfig::ball_restitution;
      position.x = margin_x;
    } else if (position.x + size.x >= field_w - margin_x) {
      velocity.x = -velocity.x * GameConfig::ball_restitution;
      position.x = field_w - margin_x - size.x;
    }
    if (position.y <= margin_y) {
      velocity.y = -velocity.y * GameConfig::ball_restitution;
      position.y = margin_y;
    } else if (position.y + size.y >= field_h - margin_y) {
      velocity.y = -velocity.y * GameConfig::ball_restitution;
      position.y = field_h - margin_y - size.y;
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