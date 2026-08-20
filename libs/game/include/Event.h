#pragma once

#include <memory>
#include <type_traits>
#include <variant>
// #include "Events.h"
#include <algorithm>
#include <cstdint>
#include <functional>
#include <glm/glm.hpp>
#include <tuple>
#include <vector>

using glm::vec2;
using std::function;
using std::tuple;
using std::vector;

struct KeyPressedEvent {
  int KeyCode;
  int RepeatCount;
};

struct KeyReleasedEvent {
  int KeyCode;
};

struct MouseClickEvent {
  vec2 coordinates;
};

using Event = std::variant<KeyPressedEvent, KeyReleasedEvent, MouseClickEvent>;
