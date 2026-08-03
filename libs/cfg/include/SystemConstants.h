#ifndef SYSTEM_CONSTANTS
#define SYSTEM_CONSTANTS

#include <array>
#include <cstdint>
#include <utility>
#include "GameConfig.h"

struct SystemConstants {
  static constexpr uint8_t num_robots = 6;
  static constexpr uint8_t num_drive_motors = 4;
  static constexpr uint8_t num_motors = num_drive_motors + 1;

  static_assert(num_robots >= 1 && num_robots <= 6 && "Check [SystemConstants]: num_robots\r\n");
  static_assert(num_motors == 5 && "Check [SystemConstants]: num_wheels\r\n");

  // static constexpr unsigned int screen_width = 950;
  // static constexpr unsigned int screen_height = 580;
  static constexpr unsigned int screen_width =
      static_cast<unsigned int>(GameConfig::field_width_mm * GameConfig::pixels_per_mm);
  static constexpr unsigned int screen_height =
      static_cast<unsigned int>(GameConfig::field_height_mm * GameConfig::pixels_per_mm);
};

#endif  // SYSTEM_CONSTANTS
