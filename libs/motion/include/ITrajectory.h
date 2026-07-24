#pragma once

#include "glm/vec2.hpp"

using glm::vec2;

class ITrajectory{
public:
  virtual ~ITrajectory() = default;

  virtual double totalTime() const = 0;
  virtual vec2 velocityAt(double t) const = 0;
  virtual vec2 positionAt(double t) const = 0;
  virtual double angVelocityAt(double t) const = 0;
  virtual vec2 getStart() const = 0;
  virtual vec2 getEnd() const = 0;
  virtual double totalAngTime() const = 0; 
};
