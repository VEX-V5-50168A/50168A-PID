#pragma once

#include "auton_menu_generated.h"

constexpr int calibration_selection_start = auton_menu::count;
// Diagnostic pages follow the three calibration pages.
constexpr int lift_page_selection = calibration_selection_start + 3;
constexpr int odom_page_selection = lift_page_selection + 1;

// Allow setup while disabled, or in standalone driver mode without field control.
// Practice autonomous and enabled matches must not be interrupted by the menu.
inline bool brain_menu_allowed(bool enabled, bool autonomous, bool match_connected) {
  return !enabled || (!autonomous && !match_connected);
}

// Poll every 20 ms, including while blocked, to consume held touches.
// motors_enabled = the robot is enabled, so the lift page can actually move motors.
int brain_menu_tick(int selection, bool allowed, bool imu_ready, bool motors_enabled = true);
