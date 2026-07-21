#pragma once

#include "glm/vec2.hpp"

class ITrajectory{
public:
  virtual ~ITrajectory() = default;

  virtual double totalTime() const;
  virtual glm::vec2 velocityAt(double t) const = 0;
  virtual glm::vec2 positionAt(double t) const = 0;
};
