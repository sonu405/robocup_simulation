#ifndef SYSTEM_CONSTANTS
#define SYSTEM_CONSTANTS

#include <array>
#include <cstdint>
#include <utility>

struct SystemConstants {
  static constexpr uint8_t num_robots = 6;
  static constexpr uint8_t num_drive_motors = 4;
  static constexpr uint8_t num_motors = num_drive_motors + 1;

  static_assert(num_robots >= 1 && num_robots <= 6 && "Check [SystemConstants]: num_robots\r\n");
  static_assert(num_motors == 5 && "Check [SystemConstants]: num_wheels\r\n");

  static constexpr unsigned int screen_width = 950;
  static constexpr unsigned int screen_height = 580;
  // --- Real-world field size (SSL Division A field) ---------------------
  // TODO: replace with your actual measured field width if it differs.
  // This is the ONE place that ties the simulator's pixel canvas to real
  // meters. Every other pixel<->meter conversion in the codebase should
  // derive from pixels_per_meter, not invent its own scale.
  static constexpr double field_width_m = 12.0;
  static constexpr double field_height_m =
      field_width_m * (static_cast<double>(screen_height) / screen_width);

  static constexpr double pixels_per_meter = screen_width / field_width_m;

  static constexpr double metersToPixels(double meters) { return meters * pixels_per_meter; }
  static constexpr double pixelsToMeters(double pixels) { return pixels / pixels_per_meter; }
};

#endif  // SYSTEM_CONSTANTS
