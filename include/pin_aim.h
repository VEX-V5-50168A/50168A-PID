#pragma once
#include <cstdint>

namespace pin_aim {
enum class UpAction { none, send_run, aim };
constexpr uint32_t hold_ms = 250;

// Only a completed recording shares Up. Latch its availability at press time so
// a recording finishing under a held button cannot turn an aim into a USB send.
class UpButton {
 public:
  UpAction update(bool down, bool enabled, bool can_send, uint32_t now_ms) {
    if (!enabled || wait_for_release_) {
      wait_for_release_ = down;
      was_down_ = false;
      return UpAction::none;
    }
    if (down && !was_down_) {
      pressed_ms_ = now_ms;
      send_eligible_ = can_send;
    }
    if (!can_send) send_eligible_ = false;
    const bool aim = !send_eligible_ || now_ms - pressed_ms_ >= hold_ms;
    const bool tap = was_down_ && !down && !aim;
    was_down_ = down;
    if (tap) return UpAction::send_run;
    return down && aim ? UpAction::aim : UpAction::none;
  }

  uint32_t pressed_ms() const { return pressed_ms_; }

 private:
  bool wait_for_release_ = true; // Ignore a button carried into driver control.
  bool was_down_ = false;
  bool send_eligible_ = false;
  uint32_t pressed_ms_ = 0;
};

struct GripOffset {
  bool visible;
  int x, y; // Pixels from the calibrated claw sight, positive right and down.
};

struct Steering {
  float turn_pct;
  const char* status; // Null when the driver owns steering.
  GripOffset offset;
};

void poll_camera(bool up_down); // Called by main(), outside the driver loop.
Steering steering(UpAction action, uint32_t pressed_ms, float manual_turn_pct, bool hard_brake);
} // namespace pin_aim
