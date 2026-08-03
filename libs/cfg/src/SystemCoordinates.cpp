#include "SystemCoordinates.h"
#include "FieldCoordinates.h"

/*
 * screenToRRTX / rrtxToScreen
 * ----------------------------
 * Maps between pixel screen space and RRTX real-world coordinates (meters).
 * Origin in real-world space is the field center; origin in pixel space is
 * the top-left corner of the screen.
 *
 * After calibration the field outer boundary is:
 *   FIELD_OUTER_WIDTH_M  = 2.900 m  →  950 px
 *   FIELD_OUTER_HEIGHT_M = 4.750 m  →  580 px
 *
 * Real-world range (centered at 0):
 *   x ∈ [-1.450, +1.450] m
 *   y ∈ [-2.375, +2.375] m
 */

std::pair<double, double> screenToRRTX(const std::pair<double, double>& pos) {
  // pixel → meters (with center-origin)
  double x_m = (pos.first  / SystemConstants::screen_width)  * FieldCoordinates::FIELD_OUTER_WIDTH_M
               - FieldCoordinates::FIELD_OUTER_WIDTH_M  / 2.0;
  double y_m = (pos.second / SystemConstants::screen_height) * FieldCoordinates::FIELD_OUTER_HEIGHT_M
               - FieldCoordinates::FIELD_OUTER_HEIGHT_M / 2.0;
  return {x_m, y_m};
}

std::pair<double, double> rrtxToScreen(const std::pair<double, double>& p) {
  // meters (center-origin) → pixels
  double px_x = (p.first  + FieldCoordinates::FIELD_OUTER_WIDTH_M  / 2.0)
                / FieldCoordinates::FIELD_OUTER_WIDTH_M  * SystemConstants::screen_width;
  double px_y = (p.second + FieldCoordinates::FIELD_OUTER_HEIGHT_M / 2.0)
                / FieldCoordinates::FIELD_OUTER_HEIGHT_M * SystemConstants::screen_height;
  return {px_x, px_y};
}

std::pair<double, double> screenToRRTX(double x, double y) {
  return screenToRRTX({x, y});
}

std::pair<double, double> rrtxToScreen(double x, double y) {
  return rrtxToScreen({x, y});
}