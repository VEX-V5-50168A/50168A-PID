#include "vex.h"
#include "pin_aim.h"
#include <atomic>
#include <strings.h>

namespace pin_aim {
namespace {
constexpr int aim_x_px = 160; // Measure centerX with a Pin centered in the open claw.
constexpr int deadband_px = 8;
constexpr float turn_pct_per_px = 0.30f;
constexpr float max_turn_pct = 20.0f;
constexpr int min_score = 65;
constexpr uint32_t poll_ms = 50;
constexpr uint32_t max_age_ms = 150;

struct Frame {
  uint32_t read_ms;
  int16_t center_x; // -1 when this snapshot contains no qualifying Pin.
  bool connected;
};
std::atomic<Frame> latest{Frame{0, -1, false}};

bool is_override_pin(const aivision::object& object) {
  // In the Override model IDs 0..3 are Pins and 4 is a Cup. Other models reuse
  // those IDs for balls and rings, so also check the class label from the camera.
  if (!object.exists || object.id < 0 || object.id > 3 || object.score < min_score ||
      object.width <= 0 || object.height <= 0 || object.centerX < 0 || object.centerX > 320) return false;
  const char* label = object.className;
  for (const char* p = label; p && *p; ++p) {
    if (strncasecmp(p, "pin", 3) == 0) return true;
  }
  return false;
}
} // namespace

void poll_camera(bool up_down) {
  static bool model_enabled = false;
  static uint32_t last_read_ms = 0;
  if (!up_down) {
    model_enabled = false;
    return;
  }
  const uint32_t now = timer::system();
  if (now - last_read_ms < poll_ms) return;
  last_read_ms = now;

  Frame frame{now, -1, PinCamera.installed()};
  if (frame.connected) {
    if (!model_enabled) PinCamera.modelDetection(true); // Including a camera plugged in after boot.
    const int count = PinCamera.takeSnapshot(aivision::ALL_AIOBJS, 24);
    int best_error = 321;
    int best_area = 0;
    for (int i = 0; i < count; ++i) {
      const auto& object = PinCamera.objects[i];
      if (!is_override_pin(object)) continue;
      const int error = std::abs(object.centerX - aim_x_px);
      const int area = object.width * object.height;
      if (error < best_error || (error == best_error && area > best_area)) {
        frame.center_x = object.centerX;
        best_error = error;
        best_area = area;
      }
    }
  }
  model_enabled = frame.connected;
  latest.store(frame, std::memory_order_relaxed);
}

Steering steering(UpAction action, uint32_t pressed_ms, float manual_turn_pct, bool hard_brake) {
  if (action != UpAction::aim || manual_turn_pct != 0 || hard_brake)
    return {manual_turn_pct, nullptr};
  const Frame frame = latest.load(std::memory_order_relaxed);
  const uint32_t now = timer::system();
  const uint32_t age = now - frame.read_ms;
  if (age > max_age_ms || age > now - pressed_ms) return {0, "AIM WAIT"};
  if (!frame.connected) return {0, "AIM NO CAM"};
  if (frame.center_x < 0) return {0, "AIM NO PIN"};
  const int error = frame.center_x - aim_x_px;
  if (std::abs(error) <= deadband_px) return {0, "AIM CENTER"};
  const float magnitude = std::min(max_turn_pct, (std::abs(error) - deadband_px) * turn_pct_per_px);
  return error > 0 ? Steering{magnitude, "AIM RIGHT"} : Steering{-magnitude, "AIM LEFT"};
}
} // namespace pin_aim
