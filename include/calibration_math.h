#pragma once
#include <cmath>

namespace calibration_math {

inline bool positive_finite(double value) {
  return std::isfinite(value) && value > 0;
}

inline bool gyro_scale(double raw_delta, int turns, double current_scale,
                       double& suggested_scale) {
  if (!std::isfinite(raw_delta) || turns < 1 || turns > 5 ||
      !positive_finite(current_scale)) return false;
  const double per_turn = std::fabs(raw_delta) / turns;
  // Reject an unfinished turn or a wrong turn count; the user provides the
  // physical full-turn reference, not the current IMU heading.
  if (per_turn < current_scale * 0.8 || per_turn > current_scale * 1.2) return false;
  suggested_scale = per_turn;
  return true;
}

inline bool straight_distance(double left, double right, double heading_delta) {
  if (!std::isfinite(left) || !std::isfinite(right) ||
      !std::isfinite(heading_delta) || left * right <= 0) return false;
  const double distance = std::fabs((left + right) / 2);
  return distance >= 6 && std::fabs(left - right) <= distance * 0.10 &&
         std::fabs(heading_delta) <= 5;
}

inline bool wheel_diameter(double current_diameter, double actual_distance,
                           double measured_distance, double& suggested_diameter) {
  if (!std::isfinite(current_diameter) || current_diameter == 0 ||
      !positive_finite(actual_distance) || !std::isfinite(measured_distance) ||
      std::fabs(measured_distance) < 0.1) return false;
  const double result = current_diameter * actual_distance / std::fabs(measured_distance);
  if (!std::isfinite(result)) return false;
  suggested_diameter = result; // Preserve a negative tracker diameter used for reversal.
  return true;
}

} // namespace calibration_math
