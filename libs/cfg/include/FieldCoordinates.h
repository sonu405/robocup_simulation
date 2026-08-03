#ifndef FIELD_COORDINATES_H
#define FIELD_COORDINATES_H

/**
 * FieldCoordinates
 * ----------------
 * Single source of truth for field dimensions and pixel<->meter conversion.
 *
 * Field dimensions (from field diagram):
 *   Outer boundary  : 2900 mm wide  x  4750 mm tall
 *   Inner play area : 2380 mm wide  x  3570 mm tall
 *   Goal mouth      :  800 mm wide
 *   Goal depth      :  400 mm deep
 *
 * The simulator window (950 x 580 px) represents the full outer boundary.
 * Therefore:
 *   pixels_per_meter_x = screen_width  / FIELD_OUTER_WIDTH_M
 *                      = 950 / 2.9 ≈ 327.6 px/m
 *   pixels_per_meter_y = screen_height / FIELD_OUTER_HEIGHT_M
 *                      = 580 / 4.75 ≈ 122.1 px/m
 *
 * NOTE: The simulator renders the field in landscape orientation while the
 * physical field diagram shows it in portrait. X maps to field width (2900 mm)
 * and Y maps to field height (4750 mm).
 *
 * Usage:
 *   // Convert a meter position to pixels for rendering:
 *   glm::vec2 px = FieldCoordinates::metersToPixels(pos_m);
 *
 *   // Convert a pixel position to meters for logic/physics:
 *   glm::vec2 m  = FieldCoordinates::pixelsToMeters(pos_px);
 *
 *   // Convert a scalar distance (e.g. radius):
 *   float r_px = FieldCoordinates::metersToPixelsX(robot_radius_m);
 */

#include <glm/glm.hpp>
#include "SystemConstants.h"

struct FieldCoordinates {
  // ---- Physical field dimensions in meters --------------------------------
  static constexpr float FIELD_OUTER_WIDTH_M  = 2.900f;   // full outer boundary width
  static constexpr float FIELD_OUTER_HEIGHT_M = 4.750f;   // full outer boundary height

  static constexpr float FIELD_INNER_WIDTH_M  = 2.380f;   // inner play-area width
  static constexpr float FIELD_INNER_HEIGHT_M = 3.570f;   // inner play-area height

  static constexpr float GOAL_WIDTH_M  = 0.800f;          // goal mouth width
  static constexpr float GOAL_DEPTH_M  = 0.400f;          // goal depth

  // Border between outer boundary and inner play area (symmetric)
  static constexpr float BORDER_X_M =
      (FIELD_OUTER_WIDTH_M - FIELD_INNER_WIDTH_M) / 2.0f;   // ≈ 0.260 m each side
  static constexpr float BORDER_Y_M =
      (FIELD_OUTER_HEIGHT_M - FIELD_INNER_HEIGHT_M) / 2.0f; // ≈ 0.590 m each side

  // ---- Robot / ball physical sizes ----------------------------------------
  // Derived from RobotWheelConfig::CHASSIS_RADIUS_M = 0.085 m
  static constexpr float ROBOT_RADIUS_M = 0.085f;
  static constexpr float BALL_RADIUS_M  = 0.043f;   // standard SSL ball ~43 mm radius

  // ---- Derived pixel-per-meter scales (computed from SystemConstants) ------
  static constexpr float PPM_X =
      static_cast<float>(SystemConstants::screen_width)  / FIELD_OUTER_WIDTH_M;
  static constexpr float PPM_Y =
      static_cast<float>(SystemConstants::screen_height) / FIELD_OUTER_HEIGHT_M;

  // =========================================================================
  //  Conversion functions — all inline for zero-overhead use everywhere
  // =========================================================================

  /**
   * Convert a 2D position in meters to pixels.
   * Use this when handing coordinates to the renderer.
   */
  static inline glm::vec2 metersToPixels(float x_m, float y_m) {
    return glm::vec2(x_m * PPM_X, y_m * PPM_Y);
  }
  static inline glm::vec2 metersToPixels(glm::vec2 pos_m) {
    return metersToPixels(pos_m.x, pos_m.y);
  }

  /**
   * Convert a 2D pixel position to meters.
   * Use this when receiving camera/mouse input or doing physics logic.
   */
  static inline glm::vec2 pixelsToMeters(float x_px, float y_px) {
    return glm::vec2(x_px / PPM_X, y_px / PPM_Y);
  }
  static inline glm::vec2 pixelsToMeters(glm::vec2 pos_px) {
    return pixelsToMeters(pos_px.x, pos_px.y);
  }

  /**
   * Scalar conversions (for radii, clearance distances, etc.).
   * Use the X-axis scale as the default for isotropic objects.
   */
  static inline float metersToPixelsX(float m) { return m * PPM_X; }
  static inline float metersToPixelsY(float m) { return m * PPM_Y; }
  static inline float pixelsToMetersX(float px) { return px / PPM_X; }
  static inline float pixelsToMetersY(float px) { return px / PPM_Y; }

  /**
   * Returns the pixel size (width, height) for an object with the given
   * physical radius, as a diameter vec2 suitable for GameObject::size.
   */
  static inline glm::vec2 radiusToPixelSize(float radius_m) {
    float diameter_px_x = 2.0f * radius_m * PPM_X;
    float diameter_px_y = 2.0f * radius_m * PPM_Y;
    return glm::vec2(diameter_px_x, diameter_px_y);
  }

  /**
   * Returns the pixel-space radius for rendering, using the X scale.
   */
  static inline float radiusToPixels(float radius_m) {
    return radius_m * PPM_X;
  }

  /**
   * Border offsets in pixels (distance from screen edge to play area edge).
   */
  static constexpr float BORDER_X_PX = BORDER_X_M * PPM_X;
  static constexpr float BORDER_Y_PX = BORDER_Y_M * PPM_Y;
};

#endif  // FIELD_COORDINATES_H
