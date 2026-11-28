#pragma once
#include <cstdint>
#include "vision_tuning.h"

namespace pin_aim {
constexpr int image_center_x = 160; // Optical axis with the camera facing straight ahead.
using vision_tuning::deadband_px;
constexpr int claw_target_x = image_center_x + vision_tuning::claw_x_offset_px;
static_assert(claw_target_x > deadband_px && claw_target_x < 320 - deadband_px, "Claw aim line outside usable image");
enum class UpAction { none, send_run, aim };
constexpr uint32_t send_hold_ms = 600;

// A tap arms on release. A second press cancels immediately. Only a recording
// available throughout a long press can consume its release for a USB send.
class UpButton {
 public:
  UpAction update(bool down, bool enabled, bool can_send, uint32_t now_ms) {
    if (!enabled || wait_for_release_) {
      wait_for_release_ = down;
      was_down_ = false;
      active_ = false;
      return UpAction::none;
    }
    if (down && !was_down_) {
      pressed_ms_ = now_ms;
      send_eligible_ = can_send;
      arm_on_release_ = !active_;
      active_ = false;
    }
    if (!can_send) send_eligible_ = false;
    const bool released = was_down_ && !down;
    was_down_ = down;
    if (released) {
      if (send_eligible_ && now_ms - pressed_ms_ >= send_hold_ms) return UpAction::send_run;
      active_ = arm_on_release_;
    }
    return active_ ? UpAction::aim : UpAction::none;
  }

  void cancel() { active_ = arm_on_release_ = false; }

 private:
  bool wait_for_release_ = true; // Ignore a button carried into driver control.
  bool was_down_ = false;
  bool send_eligible_ = false;
  bool active_ = false;
  bool arm_on_release_ = false;
  uint32_t pressed_ms_ = 0;
};

struct AimReadout {
  const char* piece; // Null without a tracked Pin.
  int x_error; // Target X minus claw aim line, in pixels. Positive is right.
  int center_y; // Grip row: Pin grasp point or estimated Cup rim; -1 for uncertain pairing.
};

struct Steering {
  float turn_pct;
  const char* status; // Null when the driver owns steering.
  AimReadout readout;
  float lift_pct; // Signed DR4B velocity request, positive raises.
  bool close_claw;
};

// The driver loop owns this guard. Brief misses and direction changes do not
// refill the turn budget. Temperature hysteresis persists across re-arming.
class TurnGuard {
 public:
  void sample_temperature(double hottest) {
    if (hottest >= vision_tuning::turn_hot_c) hot_ = true;
    else if (hottest <= vision_tuning::turn_resume_c) hot_ = false;
  }

  void reset_budget() { used_ms_ = 0; turning_ = false; }

  void apply(Steering& steer, uint32_t now) {
    if (turning_) {
      const uint32_t elapsed = now - prior_ms_;
      const uint32_t remaining = vision_tuning::turn_budget_ms - used_ms_;
      used_ms_ += elapsed < remaining ? elapsed : remaining;
    }
    prior_ms_ = now;
    turning_ = false;
    if (!steer.status || steer.close_claw) return;
    if (hot_ || used_ms_ >= vision_tuning::turn_budget_ms) {
      steer.turn_pct = 0;
      steer.status = hot_ ? "AIM HOT" : "AIM LIMIT";
    } else turning_ = steer.turn_pct != 0;
  }

 private:
  bool hot_ = false, turning_ = false;
  uint32_t used_ms_ = 0, prior_ms_ = 0;
};

// A nonzero session is the start time of uninterrupted automatic control.
void poll_camera(uint32_t session); // Called only by the camera task.
Steering steering(UpAction action, uint32_t session, float manual_turn_pct, bool hard_brake);
} // namespace pin_aim
