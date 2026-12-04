#pragma once

#include <cmath>
#include "anti_tip.h"
#include "driver_throttle.h"

namespace drive_assist {
constexpr float low_speed_stop_pct = 25.0f; // Both shaped forward command and wheel speed.
constexpr double neutral_rearm_ms = 300;
constexpr double fast_stop_early_ms = 300; // Catch a fast stick-release stop at any lift height.
}

// The driver-control drive decision for one 10 ms loop, kept free of VEX calls
// so the hand-offs between its parts can be tested (tests/check_control.py):
//   1. Hard brake (L2 held): forward and turn 0, skips the lift ramp.
//   2. Otherwise the lift ramp eases deceleration with the lift raised.
//   3. Anti-tip: takes over forward/back when the robot tips (early catch only
//      with the lift raised or just after a fast stop, outside hard brakes and
//      low-speed neutral stops);
//      afterwards its correction fades until braking or neutral/level cancels it.
//   4. The lift ramp is re-anchored to an assist correction, to the brake, or
//      once on the hand-back loop to the fade's (scaled) start, never to the
//      fade after that (the fade must not become its own target).
//   5. Pauses and IMU blips clear per-activation state but keep a give-up.
struct DriveCommand {
  float forward_pct = 0;
  float turn_pct = 0;
  bool assist_active = false;
  bool assist_started = false; // The assist took over this loop.
  bool still_moving = false;   // Commanded motion the stick no longer asks for (assist, fade, ramp).
  bool allow_rpm_sync = false;
};

class DriveAssist {
 public:
  void reset() {
    anti_tip_.reset_transient();
    tilt_rate_.reset();
    ramp_.reset();
    last_ms_ = -1;
    neutral_rearm_after_ms_ = 0;
    fast_stop_early_until_ms_ = 0;
    previous_forward_ = 0;
    was_neutral_ = true;
    low_speed_stop_ = false;
  }

  // stick_forward_pct / stick_turn_pct: the driver's shaped stick.
  // tilt_ok: assist armed and IMU usable this loop; tilt_deg: nose up positive.
  // measured_speed_pct: maximum absolute wheel speed, normalized to motor RPM.
  // Missing/invalid feedback cannot establish a low-speed stop.
  DriveCommand step(float stick_forward_pct, float stick_turn_pct, bool hard_brake,
                    float lift_fraction, bool tilt_ok, float tilt_deg, double now_ms,
                    float measured_speed_pct = NAN) {
    DriveCommand out;
    const float dt_s = last_ms_ < 0 ? 0.0f : static_cast<float>((now_ms - last_ms_) / 1000.0);
    last_ms_ = now_ms;

    const bool neutral = hard_brake || (stick_forward_pct == 0 && stick_turn_pct == 0);
    if (!neutral) {
      low_speed_stop_ = false;
      neutral_rearm_after_ms_ = 0;
      fast_stop_early_until_ms_ = 0;
    } else if (!was_neutral_) {
      // Require both a small driver command and low measured wheel speed.
      // Latch until driving resumes: waiting out a timer must not turn a
      // lingering mechanical rebound into another full-power correction.
      low_speed_stop_ = std::isfinite(measured_speed_pct) &&
          std::fabs(previous_forward_) <= drive_assist::low_speed_stop_pct &&
          std::fabs(measured_speed_pct) <= drive_assist::low_speed_stop_pct;
      const bool fast_release = !hard_brake && std::isfinite(measured_speed_pct) &&
          std::fabs(previous_forward_) > drive_assist::low_speed_stop_pct &&
          std::fabs(measured_speed_pct) > drive_assist::low_speed_stop_pct;
      // The wheels can stop before the body pitches. Remember the release
      // briefly instead of requiring the wheels to still be moving at 5 deg.
      fast_stop_early_until_ms_ = fast_release ? now_ms + drive_assist::fast_stop_early_ms : 0;
    }
    was_neutral_ = neutral;
    previous_forward_ = stick_forward_pct;

    float forward = stick_forward_pct;
    float turn = stick_turn_pct;
    if (hard_brake) {
      forward = 0;
      turn = 0;
    } else {
      forward = ramp_.update(forward, lift_fraction, dt_s);
    }

    bool was_active = false;
    if (tilt_ok && std::isfinite(tilt_deg)) {
      was_active = anti_tip_.active();
      const float rate = tilt_rate_.update(tilt_deg, now_ms);
      float correction = 0;
      const bool early_ok = (lift_fraction > 0 || now_ms < fast_stop_early_until_ms_) &&
          !hard_brake && !low_speed_stop_ &&
          now_ms >= neutral_rearm_after_ms_;
      if (anti_tip_.update(tilt_deg, rate, early_ok, now_ms, correction)) {
        forward = correction; // The assist owns forward/back; drive straight.
        turn = 0;
      } else if (hard_brake) {
        anti_tip_.cancel_release();
      } else {
        const bool resume_acceleration = std::fabs(tilt_deg) < anti_tip::exit_deg &&
            forward * stick_forward_pct > 0;
        forward = anti_tip_.limit_after_release(forward, now_ms, resume_acceleration);
      }
      out.assist_started = anti_tip_.active() && !was_active;
      if (out.assist_started) fast_stop_early_until_ms_ = 0; // One catch, not repeated rebound catches.
    } else {
      anti_tip_.reset_transient();
      tilt_rate_.reset();
      fast_stop_early_until_ms_ = 0;
    }

    // At neutral, do not keep driving after the body has returned near level.
    // A short early-catch inhibit prevents the normal rebound from restarting
    // recovery; a real >= enter_deg tip can still trigger immediately.
    const bool neutral_level = stick_forward_pct == 0 && stick_turn_pct == 0 &&
        tilt_ok && std::isfinite(tilt_deg) && std::fabs(tilt_deg) < anti_tip::exit_deg;
    if (neutral_level && !anti_tip_.active() &&
        (was_active || anti_tip_.releasing() || now_ms < neutral_rearm_after_ms_)) {
      if (was_active || anti_tip_.releasing()) {
        neutral_rearm_after_ms_ = now_ms + drive_assist::neutral_rearm_ms;
      }
      anti_tip_.cancel_release();
      ramp_.reset(0);
      forward = 0;
      turn = 0;
    }
    const bool handed_back = was_active && !anti_tip_.active();
    if (anti_tip_.active() || hard_brake || handed_back) ramp_.reset(forward);
    out.forward_pct = forward;
    out.turn_pct = turn;
    out.assist_active = anti_tip_.active();
    const bool releasing = anti_tip_.releasing();
    out.still_moving = out.assist_active || releasing || std::fabs(ramp_.output()) > 0.5f;
    // Brake, tip recovery and its fade own the output; keep the lift ramp's stop/reversal unmodified.
    out.allow_rpm_sync = !hard_brake && !out.assist_active && !releasing && forward * stick_forward_pct > 0;
    return out;
  }

 private:
  AntiTip anti_tip_;
  TiltRate tilt_rate_;
  LiftRamp ramp_;
  double last_ms_ = -1;
  double neutral_rearm_after_ms_ = 0;
  double fast_stop_early_until_ms_ = 0;
  float previous_forward_ = 0;
  bool was_neutral_ = true;
  bool low_speed_stop_ = false;
};
