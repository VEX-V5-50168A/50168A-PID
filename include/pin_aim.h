#pragma once
#include <cstdint>

namespace pin_aim {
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
  int x_error; // Pin center minus image center, in pixels. Positive is right.
};

struct Steering {
  float turn_pct;
  const char* status; // Null when the driver owns steering.
  AimReadout readout;
  bool close_claw;
};

// A nonzero session is the start time of uninterrupted automatic control.
void poll_camera(uint32_t session); // Called by main(), outside the driver loop.
Steering steering(UpAction action, uint32_t session, float manual_turn_pct, bool hard_brake);
} // namespace pin_aim
