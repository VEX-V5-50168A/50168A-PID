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

// Gentle stop and start with the lift raised: hard stops and launches with a
// high center of mass pitch the robot and can tip it. With the lift up, the
// forward command ramps toward the stick instead of jumping; the higher the
// lift, the slower. With the lift low everything stays instant. Reversing
// slows to zero first. The hard-brake button bypasses this (src/main.cpp).
namespace lift_ramp {
constexpr float lift_free_deg = 40.0f;  // Bar angle at or below which nothing is ramped.
constexpr float slowest_stop_s = 0.6f;  // Full speed -> 0 with the lift at the top.
constexpr float slowest_start_s = 0.5f; // 0 -> full speed with the lift at the top (0 = never ramp).
}

// 0 with the lift low (instant), rising to 1 at the top (slowest ramps).
inline float lift_ramp_fraction(float lift_deg, float lift_top_deg) {
  if (!std::isfinite(lift_deg)) return 1; // Unknown height: be safe.
  if (lift_deg <= lift_ramp::lift_free_deg) return 0;
  const float span = lift_top_deg - lift_ramp::lift_free_deg;
  if (!(span > 0) || lift_deg >= lift_top_deg) return 1;
  return (lift_deg - lift_ramp::lift_free_deg) / span;
}

class LiftRamp {
 public:
  // Set the current command (after a hard brake, a pause, or another
  // controller such as the anti-tip assist took over).
  void reset(float pct = 0) { output_ = pct; }
  float output() const { return output_; }

  float update(float requested, float lift_fraction, float dt_s) {
    const bool reversing = requested * output_ < 0;
    const bool slowing = reversing || std::fabs(requested) < std::fabs(output_);
    const float ramp_s = (slowing ? lift_ramp::slowest_stop_s : lift_ramp::slowest_start_s) * lift_fraction;
    if (!(ramp_s > 0)) {
      output_ = requested; // Lift low: instant.
      return output_;
    }
    if (!(dt_s > 0)) return output_; // No time measured yet (first loop after a pause): no jump.
    // A delayed loop must not turn a long pause into one big step.
    const float step = 100.0f * std::min(dt_s, 0.02f) / ramp_s;
    const float target = reversing ? 0.0f : requested; // Reverse through zero.
    if (std::fabs(target - output_) <= step) {
      output_ = target;
    } else {
      output_ += target > output_ ? step : -step;
    }
    return output_;
  }

 private:
  float output_ = 0;
};
