#ifndef GAMEOBJECT_H
#define GAMEOBJECT_H

#include <glm/glm.hpp>
#include <memory>
#include <optional>

#include "ITrajectory.h"
#include "SpriteRenderer.h"
#include "Texture.h"

class GameObject {
 public:
  glm::vec2 position, size, velocity;
  float ang_vel;
  float rotation;
  bool lock;
  float radius;
  float charge;
  float kick;  // 1.0f = kick requested, 0.0f = idle
  GameObject* owner;
  double sim_clock;

  // Motion tracking
  std::unique_ptr<ITrajectory> trajectory;
  double current_segment_time = 0.0;

  // Needed by SpliceTrajectoryGenerator
  std::optional<glm::vec2> last_chosen_intermediate_target;

  GameObject(double sim_clock);
  GameObject(double sim_clock, glm::vec2 pos, float radius, glm::vec2 velocity,
             Texture2D sprite, bool isLock);
  GameObject(double sim_clock, glm::vec2 pos, glm::vec2 size, Texture2D sprite,
             bool isLock, glm::vec3 color = glm::vec3(1.0f),
             glm::vec2 velocity = glm::vec2(0.0f, 0.0f));

  virtual void Draw(SpriteRenderer& renderer);

  glm::vec2 Move(float dt, unsigned int window_width,
                 unsigned int window_length);
  void Reset(glm::vec2 position, glm::vec2 velocity);
  glm::vec2 GetCenter() const { return position + size * 0.5f; }
  Texture2D &getSprite();
  glm::vec3 getColor();

 private:
  glm::vec3 color;
  bool is_solid;
  Texture2D sprite;
  bool sticky, pass_through;
  bool Destroyed;
};

#endif