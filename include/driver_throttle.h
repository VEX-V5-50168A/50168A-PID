#pragma once

#include <algorithm>
#include <cmath>

// Driver-only response, in joystick/output percent. Continuous at the deadband
// and knee: no minimum-voltage jump as the stick leaves center.
class DriverThrottle {
 public:
  static float target(float stick) {
    const float magnitude = std::min(100.0f, std::fabs(stick));
    if (magnitude <= 5.0f) return 0;
    constexpr float knee_input = 15.0f;
    constexpr float knee_output = 20.0f;
    const float output = magnitude <= knee_input
        ? (magnitude - 5.0f) * knee_output / (knee_input - 5.0f)
        : knee_output + (magnitude - knee_input) *
            (100.0f - knee_output) / (100.0f - knee_input);
    return stick < 0 ? -output : output;
  }

  void reset(double now_ms) {
    output_ = 0;
    last_ms_ = now_ms;
  }

  float update(float stick, double now_ms) {
    const float requested = target(stick);
    // A delayed loop must not turn a long pause into a full-power step.
    const float dt = static_cast<float>(std::max(0.0, std::min(20.0, now_ms - last_ms_)));
    last_ms_ = now_ms;
    if (requested == 0 || requested * output_ < 0) {
      output_ = 0; // Release immediately; reverse through zero before ramping.
    } else if (std::fabs(requested) <= std::fabs(output_)) {
      output_ = requested; // Never delay the driver's request to slow down.
    } else {
      constexpr float acceleration_pct_per_second = 200.0f;
      const float magnitude = std::min(std::fabs(requested),
          std::fabs(output_) + acceleration_pct_per_second * dt / 1000.0f);
      output_ = requested < 0 ? -magnitude : magnitude;
    }
    return output_;
  }

 private:
  float output_ = 0;
  double last_ms_ = 0;
};
