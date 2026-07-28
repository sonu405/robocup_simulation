#pragma once

#include <algorithm>

#include "ITrajectory.h"
#include "glm/detail/func_geometric.hpp"
#include "glm/detail/func_trigonometric.hpp"
#include "glm/detail/type_vec.hpp"
#include "glm/vec2.hpp"

using glm::vec2;

class IObstacle {
 public:
  virtual ~IObstacle() = default;
  virtual double distanceAt(double t, vec2 point) const = 0;
  virtual double getRadius() const = 0;
};

class TrajectoryObstacle : public IObstacle {
 public:
  ITrajectory* trajectory;
  double radius;

  TrajectoryObstacle(ITrajectory* trajectory, double radius)
      : trajectory(trajectory), radius(radius) {}

  double distanceAt(double t, vec2 point) const override {
    return glm::length(point - trajectory->positionAt(t));
  }

  double getRadius() const override { return radius; }
};

class RectangleObstacle : public IObstacle {
 public:
  vec2 min_corner;  // top left
  vec2 max_corner;  // bottom right
  double radius = 0.0f;
  bool collide_when_outside;

  RectangleObstacle(vec2 min_corner, vec2 max_corner, bool collide_when_outside)
      : min_corner(min_corner), max_corner(max_corner), collide_when_outside(collide_when_outside) {}

  double distanceAt(double t, vec2 point) const override {
    // distance to outside of box (pos -> if outside, negative if inside)

    double d = distanceToRect(point, min_corner, max_corner);
    return collide_when_outside ? -d : d;   // flip sign for boundary case
  }

  double getRadius() const override { return radius; }

  double distanceToRect(vec2 p, vec2 min_c, vec2 max_c) const {
    // distance to outside of box (pos -> if outside, negative if inside)
    double dx = std::max({min_c.x - p.x, 0.0f, p.x - max_c.x});
    double dy = std::max({min_c.y - p.y, 0.0f, p.y - max_c.y});

    double outside_dist = std::sqrt(dx * dx + dy * dy);

    if (outside_dist > 0.0f) return outside_dist;  // point is outside the box

    // point is inside — return negative distance to nearest edge (how deep
    // inside)
    float inside_dist =
        std::min({p.x - min_c.x, max_c.x - p.x, p.y - min_c.y, max_c.y - p.y});
    return -inside_dist;
  }
};