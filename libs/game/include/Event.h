#pragma once

#include <memory>
#include <type_traits>
#include <variant>
// #include "Events.h"
#include <functional>
#include <vector>
#include <tuple>
#include <cstdint>
#include <algorithm>
#include <glm/glm.hpp>


using std::vector;
using std::tuple;
using std::function;
using glm::vec2;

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
