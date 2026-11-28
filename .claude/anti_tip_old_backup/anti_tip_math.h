#pragma once
#include <algorithm>
#include <cmath>
#include "anti_tip_config.h"

// Hardware-free controller. Positive tilt = nose down; positive voltage = forward.
class AntiTipController {
 public:
  void reset() { started_ = false; common_ = rate_ = recovery_s_ = last_correction_ = 0; locked_ = false; }
  bool settled() const { return !started_ || (std::fabs(common_) < 0.01f && std::fabs(last_correction_) < 0.05f); }
  void update(float& left, float& right, float tilt, float raw_rate, double now_ms) {
    namespace cfg = anti_tip_config;
    if (!std::isfinite(tilt) || !std::isfinite(raw_rate) || !std::isfinite(now_ms) ||
        !std::isfinite(left) || !std::isfinite(right)) { reset(); return; }
    const double elapsed = now_ms - last_ms_;
    const bool fresh = !started_ || elapsed > 100 || elapsed < 0;
    if (fresh) { reset(); rate_ = raw_rate; }
    const float dt = fresh ? 0.01f : std::max(0.0f, std::min(0.02f, float(elapsed / 1000.0)));
    started_ = true;
    last_ms_ = now_ms;
    if (dt > 0) {
      rate_ += dt / (cfg::rate_filter_seconds + dt) * (raw_rate - rate_);
    }
    // Follow the driver immediately. Only measured IMU tilt/rate can add output.
    common_ = clamp((left + right) / 2, -12, 12);
    const float error = deadband(tilt, cfg::deadband_deg);
    const float rate_error = deadband(rate_, cfg::rate_deadband_dps);
    if (error == 0 && rate_error == 0) { recovery_s_ = 0; locked_ = false; }
    else recovery_s_ += dt;
    if (std::fabs(tilt) >= cfg::max_recovery_deg || recovery_s_ >= cfg::max_recovery_seconds)
      locked_ = true;
    const float correction = locked_ ? 0 : clamp(cfg::kp * error + cfg::kd * rate_error,
        -cfg::max_correction_volts, cfg::max_correction_volts);
    last_correction_ = correction;
    // Give fore/aft recovery priority; reduce turning when voltage headroom is exhausted.
    const float forward = clamp(common_ + correction, -12, 12);
    const float turn = clamp((left - right) / 2, -(12 - std::fabs(forward)), 12 - std::fabs(forward));
    left = forward + turn;
    right = forward - turn;
  }
 private:
  static float clamp(float x, float lo, float hi) { return std::max(lo, std::min(hi, x)); }
  static float deadband(float x, float width) {
    return x > width ? x - width : (x < -width ? x + width : 0);
  }
  bool started_ = false, locked_ = false;
  double last_ms_ = 0;
  float common_ = 0, rate_ = 0, recovery_s_ = 0, last_correction_ = 0;
};
