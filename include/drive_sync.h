#pragma once

#include <algorithm>
#include <cmath>

struct DriveSyncSettings {
  float kp;              // Volts per RPM of sync error.
  float max_correction;  // Maximum final voltage change on either side.
  float min_command;     // Minimum voltage on the faster-commanded side.
  float turn_cutoff;     // Turn amount at which sync fades out (0 = straight, 1 = pivot).
  float rpm_filter_ms;   // Time constant of the low-pass filter on motor RPM.
  float min_feedback_rpm;
  float full_feedback_rpm;
  float correction_slew_v_per_s;
};

constexpr DriveSyncSettings default_drive_sync_settings = {
    0.02f, 3.0f, 0.5f, 0.5f,
    60.0f, // RPM filter time constant (ms).
    40.0f, 100.0f, // Fade in as the slower side comes up to speed.
    6.0f, // Maximum rate of change of the voltage transfer (V/s).
};

// Adjust the left/right speed ratio requested by the arcade mix using filtered RPM feedback.
class DriveSync {
 public:
  explicit DriveSync(const DriveSyncSettings& settings = default_drive_sync_settings)
      : settings_(settings) {}

  void reset() {
    previous_direction_ = 0;
    correction_ = 0;
  }

  bool should_sync(float left_volt, float right_volt) const {
    return correction_weight(left_volt, right_volt) > 0;
  }

  // Voltages are in [-12, 12]. Both RPM signals use forward-positive signs and matching gear ratios.
  void apply(float& left_volt, float& right_volt, float left_rpm, float right_rpm, double now_ms) {
    const float weight = correction_weight(left_volt, right_volt);
    if (weight <= 0 || !std::isfinite(left_rpm) || !std::isfinite(right_rpm)) {
      reset();
      return;
    }

    const float direction = left_volt < 0 ? -1.0f : 1.0f;
    const double dt_ms = now_ms - previous_ms_;
    previous_ms_ = now_ms;
    if (previous_direction_ != direction || !(dt_ms >= 0 && dt_ms <= 50)) {
      previous_direction_ = direction;
      filtered_left_rpm_ = left_rpm;
      filtered_right_rpm_ = right_rpm;
      correction_ = 0;
      return;
    }

    const float elapsed_ms = static_cast<float>(dt_ms);
    const float filter_weight = elapsed_ms / (settings_.rpm_filter_ms + elapsed_ms);
    filtered_left_rpm_ += filter_weight * (left_rpm - filtered_left_rpm_);
    filtered_right_rpm_ += filter_weight * (right_rpm - filtered_right_rpm_);

    const float peak_command = std::max(std::fabs(left_volt), std::fabs(right_volt));
    const float left_ratio = left_volt / peak_command;
    const float right_ratio = right_volt / peak_command;
    const float error = filtered_left_rpm_ * right_ratio - filtered_right_rpm_ * left_ratio;
    // Let both sides get rolling in the requested direction before taking voltage from either side.
    const float slower_rpm = std::min(direction * filtered_left_rpm_, direction * filtered_right_rpm_);
    const float speed_weight = clamp((slower_rpm - settings_.min_feedback_rpm) /
        (settings_.full_feedback_rpm - settings_.min_feedback_rpm), 0.0f, 1.0f);
    const float limit = std::min(settings_.max_correction,
        0.5f * std::min(std::fabs(left_volt), std::fabs(right_volt)));
    const float target = weight * speed_weight * clamp(direction * settings_.kp * error, -limit, limit);
    // Slew only the correction. The driver command can still change immediately.
    const float step = settings_.correction_slew_v_per_s * std::min(elapsed_ms, 20.0f) / 1000.0f;
    correction_ = clamp(clamp(target, correction_ - step, correction_ + step), -limit, limit);

    const float left = left_volt - correction_;
    const float right = right_volt + correction_;
    const float scale = 12.0f / std::max(12.0f, std::max(std::fabs(left), std::fabs(right)));
    // Scaling at saturation can leave the faster side more than `limit` below its request.
    left_volt = limit_voltage(left * scale, left_volt, limit);
    right_volt = limit_voltage(right * scale, right_volt, limit);
  }

 private:
  float correction_weight(float left_volt, float right_volt) const {
    const float left = std::fabs(left_volt);
    const float right = std::fabs(right_volt);
    if (!(left_volt * right_volt > 0) || std::max(left, right) < settings_.min_command ||
        !(settings_.turn_cutoff > 0)) return 0;
    const float turn = std::fabs(left - right) / (left + right);
    return std::max(0.0f, 1.0f - turn / settings_.turn_cutoff);
  }

  static float clamp(float value, float low, float high) {
    return std::max(low, std::min(high, value));
  }

  static float limit_voltage(float voltage, float requested, float limit) {
    return clamp(voltage, std::max(-12.0f, requested - limit), std::min(12.0f, requested + limit));
  }

  DriveSyncSettings settings_;
  float previous_direction_ = 0;
  double previous_ms_ = 0;
  float filtered_left_rpm_ = 0;
  float filtered_right_rpm_ = 0;
  float correction_ = 0;
};
