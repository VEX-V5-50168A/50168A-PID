#pragma once

#include <algorithm>
#include <cmath>

// Driver assist: when the robot starts to tip forward or backward, take over the
// forward/backward drive and drive toward the side it is falling. Driving the
// wheels under the center of mass, plus the motor reaction torque, rights the
// robot: nose lifting (tipping backward) -> drive backward; nose dropping
// (tipping forward) -> drive forward. A tank drive cannot fix sideways tipping.
//
// tilt_deg: signed tilt from the resting baseline, positive = nose up.
// rate_dps: how fast that tilt is changing (TiltRate below), same sign.
// IMU axis/sign and the on/off switch are in src/main.cpp (tip_use_pitch,
// tip_tilt_sign, anti_tip_on).
//
// It acts on the PREDICTED tilt, tilt + rate * lead_s, so a robot that is only
// a few degrees over but falling fast (e.g. right after a hard stop) is caught
// early, instead of waiting until it has already passed enter_deg.
namespace anti_tip {
constexpr float enter_deg = 12.0f;    // Take over once the (predicted) tilt passes this.
constexpr float exit_deg = 4.0f;      // Hand back once the predicted tilt is below this.
// Early catch (lift raised or a recent fast stop, never during a hard brake): real tilt needed
// before a fast rate alone can trigger, held for confirm_ticks loops in a row.
// Normal rocking when starting/stopping stays below this.
constexpr float min_tilt_deg = 5.0f;
constexpr int confirm_ticks = 2;
constexpr float lead_s = 0.15f;       // How far ahead to predict.
constexpr float min_pct = 60.0f;      // Correction right at enter_deg (simulation: 60 beats 40).
constexpr float pct_per_deg = 5.0f;   // Extra correction per predicted degree beyond enter_deg.
constexpr float max_pct = 100.0f;
constexpr float rate_filter_s = 0.04f; // Smooths the tilt rate (IMU noise).
// Give up if the tilt never recovers (on a ramp/platform, bad baseline, IMU
// came loose) so the robot cannot drive away on its own...
constexpr double max_active_ms = 1200;
// ...but re-arm if, after giving up, it starts falling clearly further: real
// tilt (or, where the early catch is allowed, predicted tilt) this much worse
// than when it gave up, for confirm_ticks loops in a row (one jolt is not a fall).
constexpr float rearm_extra_deg = 5.0f;
// After handing back, blend from the last correction to the driver's command
// over this time. The correction fades out instead of hard-braking (which would
// pitch the robot again). Once level, stronger input in the correction's
// direction takes over immediately; slowing and reversal still use the blend.
constexpr double release_ramp_ms = 400;
// A correction shorter than this barely moved the wheels, so its fade-out is
// scaled down: a 10 ms blip must not become 400 ms of driving.
constexpr double release_full_after_ms = 200;
} // namespace anti_tip

// Angle difference wrapped to -180..180 (roll wraps at +/-180).
inline float tilt_wrap180(float deg) { return std::remainder(deg, 360.0f); }

// Keeps the largest-magnitude excursion seen, with its sign, for the
// controller readout: shows whether the IMU saw a tip, and on which axis.
struct TiltPeak {
  float value = 0;
  void add(float deg) {
    if (std::isfinite(deg) && std::fabs(deg) > std::fabs(value)) value = deg;
  }
};

// Tilt rate in degrees/second from successive tilt readings, lightly filtered.
// Differentiating the same tilt the assist uses guarantees the same sign.
class TiltRate {
 public:
  void reset() { primed_ = false; rate_ = 0; }
  float rate() const { return rate_; }

  float update(float tilt_deg, double now_ms) {
    const double dt_ms = now_ms - last_ms_;
    if (!primed_ || !std::isfinite(tilt_deg) || !(dt_ms > 0) || dt_ms > 100) {
      // First sample, bad reading, or a long pause: restart from here.
      primed_ = std::isfinite(tilt_deg);
      last_tilt_ = tilt_deg;
      last_ms_ = now_ms;
      rate_ = 0;
      return rate_;
    }
    const float dt = static_cast<float>(dt_ms / 1000.0);
    const float raw = (tilt_deg - last_tilt_) / dt;
    rate_ += dt / (anti_tip::rate_filter_s + dt) * (raw - rate_);
    last_tilt_ = tilt_deg;
    last_ms_ = now_ms;
    return rate_;
  }

 private:
  bool primed_ = false;
  float last_tilt_ = 0;
  double last_ms_ = 0;
  float rate_ = 0;
};

class AntiTip {
 public:
  void reset() {
    active_ = false;
    locked_out_ = false;
    released_ = false;
    early_hits_ = 0;
    rearm_hits_ = 0;
  }

  // Clears the per-activation state but keeps a give-up: losing the IMU for a
  // moment or a pause is not the robot getting level again.
  void reset_transient() {
    active_ = false;
    released_ = false;
    early_hits_ = 0;
    rearm_hits_ = 0;
  }

  bool active() const { return active_; }
  bool releasing() const { return released_; } // In the post-correction fade-out.
  // The hard brake ends any fade-out; letting go of it must not resume the old correction.
  void cancel_release() { released_ = false; }

  // early_ok: allow the early (rate-predicted) catch. Pass true only with the
  // lift raised or a recent fast stop, with no hard brake; otherwise a real tilt past enter_deg
  // triggers. Returns true while the assist owns the drive; forward_pct is
  // then the correction (positive = drive forward).
  bool update(float tilt_deg, float rate_dps, bool early_ok, double now_ms, float& forward_pct) {
    const bool was_active = active_;
    const float magnitude = std::fabs(tilt_deg);
    if (!std::isfinite(rate_dps)) rate_dps = 0;
    // Predicted tilt in the direction the robot is leaning: grows when it is
    // falling further, shrinks (even below zero) when it is already recovering.
    const float side = tilt_deg >= 0 ? 1.0f : -1.0f;
    const float away = side * (tilt_deg + rate_dps * anti_tip::lead_s);
    if (magnitude < anti_tip::exit_deg) locked_out_ = false;
    const bool worse = magnitude >= locked_tilt_ + anti_tip::rearm_extra_deg ||
        (early_ok && away >= locked_away_ + anti_tip::rearm_extra_deg);
    rearm_hits_ = locked_out_ && worse ? rearm_hits_ + 1 : 0;
    if (rearm_hits_ >= anti_tip::confirm_ticks) locked_out_ = false;

    const bool real_tip = magnitude >= anti_tip::enter_deg && away >= anti_tip::enter_deg;
    const bool early_tip = early_ok && magnitude >= anti_tip::min_tilt_deg && away >= anti_tip::enter_deg;
    early_hits_ = early_tip ? early_hits_ + 1 : 0;
    // One activation pushes one way only: if the tilt crosses to the other side
    // (a glitch, or a bounce through level), hand back; correcting the other way
    // must pass the normal trigger again.
    if (active_ && (away < anti_tip::exit_deg || side != active_side_)) {
      active_ = false;
    } else if (!active_ && !locked_out_ && (real_tip || early_hits_ >= anti_tip::confirm_ticks)) {
      active_ = true;
      active_side_ = side;
      started_ms_ = now_ms;
    }
    if (active_ && now_ms - started_ms_ > anti_tip::max_active_ms) {
      active_ = false;
      locked_out_ = true;
      locked_away_ = std::max(away, anti_tip::enter_deg);
      locked_tilt_ = std::max(magnitude, anti_tip::enter_deg);
    }
    if (was_active && !active_) {
      released_ = true;
      released_ms_ = now_ms;
      last_correction_pct_ *= static_cast<float>(
          std::min(1.0, (now_ms - started_ms_) / anti_tip::release_full_after_ms));
    }
    if (!active_) return false;

    released_ = false;
    const float excess = std::max(0.0f, away - anti_tip::enter_deg);
    const float pct = std::min(anti_tip::max_pct, anti_tip::min_pct + excess * anti_tip::pct_per_deg);
    forward_pct = side > 0 ? -pct : pct;
    last_correction_pct_ = forward_pct;
    return true;
  }

  // Blend from the last correction to the driver's command after a release.
  // Once level, accelerating in the correction's direction needs no braking
  // blend. Neutral, slowing, and opposite-direction requests keep the fade.
  float limit_after_release(float driver_pct, double now_ms, bool resume_acceleration = false) {
    if (!released_) return driver_pct;
    if (resume_acceleration && driver_pct * last_correction_pct_ > 0 &&
        std::fabs(driver_pct) >= std::fabs(last_correction_pct_)) {
      released_ = false;
      return driver_pct;
    }
    const double elapsed = now_ms - released_ms_;
    if (elapsed >= anti_tip::release_ramp_ms || elapsed < 0) {
      released_ = false;
      return driver_pct;
    }
    const float f = static_cast<float>(elapsed / anti_tip::release_ramp_ms);
    return last_correction_pct_ * (1 - f) + driver_pct * f;
  }

 private:
  bool active_ = false;
  bool locked_out_ = false;
  bool released_ = false;
  int early_hits_ = 0;
  int rearm_hits_ = 0;
  float active_side_ = 1;
  double started_ms_ = 0;
  double released_ms_ = 0;
  float locked_away_ = 0;
  float locked_tilt_ = 0;
  float last_correction_pct_ = 0;
};
