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


using std::vector;
using std::tuple;
using std::function;

struct KeyPressedEvent {
    int KeyCode;
    int RepeatCount;
};

struct KeyReleasedEvent {
    int KeyCode;
};

using Event = std::variant<KeyPressedEvent, KeyReleasedEvent>;
