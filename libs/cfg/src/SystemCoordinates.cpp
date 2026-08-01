#include "SystemCoordinates.h"

std::pair<double, double> screenToRRTX(const std::pair<double, double>& pos) {
  return {(pos.first / SystemConstants::screen_width) * SystemConstants::field_width_m -
              SystemConstants::field_width_m / 2.0,
          (pos.second / SystemConstants::screen_height) * SystemConstants::field_height_m -
              SystemConstants::field_height_m / 2.0};
}

std::pair<double, double> rrtxToScreen(const std::pair<double, double>& p) {
  return {((p.first + SystemConstants::field_width_m / 2.0) / SystemConstants::field_width_m *
           SystemConstants::screen_width),
          ((p.second + SystemConstants::field_height_m / 2.0) / SystemConstants::field_height_m *
           SystemConstants::screen_height)};
}

std::pair<double, double> screenToRRTX(double x, double y) { return screenToRRTX({x, y}); }

std::pair<double, double> rrtxToScreen(double x, double y) { return rrtxToScreen({x, y}); }