#pragma once

constexpr int calibration_selection_start = 7;
// The DR4B lift page follows the three calibration pages. Like them, it runs no auton route.
constexpr int lift_page_selection = calibration_selection_start + 3;

// Allow setup while disabled, or in standalone driver mode without field control.
// Practice autonomous and enabled matches must not be interrupted by the menu.
inline bool brain_menu_allowed(bool enabled, bool autonomous, bool match_connected) {
  return !enabled || (!autonomous && !match_connected);
}

// Poll every 20 ms, including while blocked, to consume held touches.
// motors_enabled = the robot is enabled, so the lift page can actually move motors.
int brain_menu_tick(int selection, bool allowed, bool imu_ready, bool motors_enabled = true);
