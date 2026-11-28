#include "vex.h"
#include "pin_aim.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <strings.h>

namespace pin_aim {
namespace {
constexpr int image_center_x = 160; // Mount the camera facing in the direction of travel.
constexpr int deadband_px = 8;
constexpr float turn_pct_per_px = 0.30f;
constexpr float max_turn_pct = 20.0f;
constexpr int min_score = 65;
constexpr int evidence_score = 40; // Weak neighboring detections can make the Cup label uncertain.
constexpr int max_objects = 24;
constexpr uint32_t poll_ms = 50;
constexpr uint32_t max_age_ms = 150;
constexpr int close_pin_span_px = 120; // Starting value: measure the Pin box at the jaws on the robot.
constexpr int missing_frames_to_close = 3;

enum class Kind : uint8_t { wait, no_cam, no_pin, single, pair, uncertain };
enum class Pickup : uint8_t { none, near, lost };
struct Frame {
  uint32_t read_ms;
  int16_t center_x;
  Kind kind;
  Pickup pickup;
};
static_assert(sizeof(Frame) == 8, "Keep driver and camera tasks on one atomic sample");
std::atomic<Frame> latest{Frame{0, 0, Kind::wait, Pickup::none}};

bool label_ends_with(const char* label, const char* suffix) {
  if (!label) return false;
  const size_t length = std::strlen(label), n = std::strlen(suffix);
  return length >= n && strcasecmp(label + length - n, suffix) == 0;
}

bool valid_box(const aivision::object& obj, int threshold) {
  return obj.exists && obj.score >= threshold && obj.width > 0 && obj.height > 0 &&
      obj.centerX >= 0 && obj.centerX <= 320 && obj.centerY >= 0 && obj.centerY <= 240;
}

bool is_pin(const aivision::object& obj) {
  // Other models reuse Override's class IDs. Verify the camera's label as well.
  return obj.id >= 0 && obj.id <= 3 && label_ends_with(obj.className, "pin");
}

int select_pin(int count) {
  int best = -1;
  int best_error = 321, best_area = 0;
  for (int i = 0; i < count; ++i) {
    const auto& obj = PinCamera.objects[i];
    if (!valid_box(obj, min_score) || !is_pin(obj)) continue;
    const int error = std::abs(obj.centerX - image_center_x);
    const int area = obj.width * obj.height;
    if (error < best_error || (error == best_error && area > best_area)) {
      best = i;
      best_error = error;
      best_area = area;
    }
  }
  return best;
}

// Used only for the driver's Cup + Pin indicator.
enum class Relation { separate, unclear, joined };
Relation cup_relation(const aivision::object& pin, const aivision::object& cup) {
  const float dx = pin.centerX - cup.centerX, dy = pin.centerY - cup.centerY;
  const float gap_x = std::fabs(dx) - 0.5f * (cup.width + pin.width);
  const float gap_y = std::fabs(dy) - 0.5f * (cup.height + pin.height);
  const float margin = std::max(2.0f, 0.12f * std::min(cup.width, cup.height));
  if (gap_x > margin || gap_y > margin) return Relation::separate;

  const float distance = std::sqrt(dx * dx + dy * dy);
  if (distance < 2) return Relation::unclear; // Cannot choose between the two cup openings.
  const float ux = std::fabs(dx) / distance, uy = std::fabs(dy) / distance;
  // Side-view silhouette along the center-to-center line. A Cup is 80 mm across
  // and 164.5 mm long. Its projected width includes both length and diameter.
  constexpr float cup_aspect = 80.0f / 164.5f;
  const float length = (ux * cup.width + uy * cup.height) / (1 + 2 * cup_aspect * ux * uy);
  const float diameter = cup_aspect * length;
  const float fit_tol = std::max(3.0f, 0.18f * length);
  if (std::fabs(cup.width - (ux * length + uy * diameter)) > fit_tol ||
      std::fabs(cup.height - (uy * length + ux * diameter)) > fit_tol)
    return (gap_x >= 0 || gap_y >= 0) ? Relation::separate : Relation::unclear;

  // A Pin is about half the diameter of a Cup. Only the exposed part may be detected.
  const float pin_diameter = diameter * 0.5f;
  const float pin_length = ux * pin.width + uy * pin.height - 2 * ux * uy * pin_diameter;
  const float overlap = 0.5f * (length + pin_length) - distance;
  if (overlap < -margin) return Relation::separate;
  const float exposed = distance + 0.5f * (pin_length - length);
  // The opaque half of a Cup can hide half the Pin, leaving its visible box
  // ending right at the rim. Two full-length pieces touching end to end lack that cue.
  const float contact_tol = std::max(2.0f, 0.035f * length);
  const bool half_pin_at_lip = pin_length >= 0.35f * length && pin_length <= 0.65f * length &&
      std::fabs(overlap) <= contact_tol;
  if (length < 12 || pin_length < 0.2f * length || pin_length > 1.45f * length ||
      std::fabs(pin.width - (ux * pin_length + uy * pin_diameter)) > fit_tol ||
      std::fabs(pin.height - (uy * pin_length + ux * pin_diameter)) > fit_tol ||
      (overlap < contact_tol && !half_pin_at_lip) || exposed < 0.20f * pin_length)
    return Relation::unclear;

  // A cropped Cup's box does not show the whole silhouette.
  if (cup.centerX * 2 <= cup.width || (320 - cup.centerX) * 2 <= cup.width ||
      cup.centerY * 2 <= cup.height || (240 - cup.centerY) * 2 <= cup.height)
    return Relation::unclear;
  return Relation::joined;
}

Kind describe_pin(int pin_index, int count) {
  const auto& pin = PinCamera.objects[pin_index];
  int partner = -1;
  for (int i = 0; i < count; ++i) {
    const auto& cup = PinCamera.objects[i];
    if (cup.id != 4 || !valid_box(cup, evidence_score) || !label_ends_with(cup.className, "cup")) continue;
    const Relation relation = cup_relation(pin, cup);
    if (relation == Relation::separate) continue;
    if (partner >= 0 || relation == Relation::unclear || cup.score < min_score) return Kind::uncertain;
    partner = i;
  }
  if (partner < 0) return Kind::single;
  for (int i = 0; i < count; ++i) {
    const auto& other = PinCamera.objects[i];
    if (i != pin_index && valid_box(other, evidence_score) && is_pin(other) &&
        cup_relation(other, PinCamera.objects[partner]) != Relation::separate) return Kind::uncertain;
  }
  return Kind::pair;
}
} // namespace

void poll_camera(uint32_t session) {
  struct Track {
    int id = -1, x = 0;
    bool locked = false, near = false;
    int missing = 0;
  };
  static Track track;
  static uint32_t last_session = 0;
  static bool model_enabled = false;
  static uint32_t last_read_ms = 0;
  if (session != last_session) {
    track = {};
    model_enabled = false;
    last_session = session;
  }
  if (!session) return;
  const uint32_t now = timer::system();
  const uint32_t elapsed = now - last_read_ms;
  if (elapsed < poll_ms) return;
  last_read_ms = now;
  if (elapsed > max_age_ms) track = {};

  Frame frame{now, 0, Kind::no_cam, Pickup::none};
  if (PinCamera.installed()) {
    if (!model_enabled) PinCamera.modelDetection(true);
    const int found = PinCamera.takeSnapshot(aivision::ALL_AIOBJS, max_objects);
    const int count = std::min(found, max_objects);
    const int index = select_pin(count);
    if (found >= 0 && index < 0) {
      frame.kind = Kind::no_pin;
      if (!track.locked) track.id = -1;
      track.near = false;
      if (track.locked) {
        if (track.missing < missing_frames_to_close) ++track.missing;
        if (track.missing == missing_frames_to_close) frame.pickup = Pickup::lost;
      }
    } else if (index >= 0) {
      const auto& pin = PinCamera.objects[index];
      frame.center_x = pin.centerX;
      const int span = std::max(pin.width, pin.height);
      const int tolerance = std::max(12, std::min(36, span / 2));
      const bool same_pin = pin.id == track.id && std::abs(frame.center_x - track.x) <= tolerance;
      const bool near = span >= close_pin_span_px;
      frame.kind = same_pin ? describe_pin(index, count) : Kind::wait;
      if (same_pin && track.near && near) frame.pickup = Pickup::near;
      track.id = pin.id;
      track.x = frame.center_x;
      track.locked = same_pin;
      track.near = near;
      track.missing = 0;
    }
  }
  model_enabled = frame.kind != Kind::no_cam;
  if (!model_enabled) track = {};
  latest.store(frame, std::memory_order_relaxed);
}

Steering steering(UpAction action, uint32_t session, float manual_turn_pct, bool hard_brake) {
  if (action != UpAction::aim || manual_turn_pct != 0 || hard_brake)
    return {manual_turn_pct, nullptr, {}, false};
  const Frame frame = latest.load(std::memory_order_relaxed);
  const uint32_t now = timer::system();
  const uint32_t age = now - frame.read_ms;
  if (!session || age > max_age_ms || age >= now - session || frame.kind == Kind::wait)
    return {0, "AIM WAIT", {}, false};
  if (frame.pickup != Pickup::none) return {0, frame.pickup == Pickup::near ? "GRAB NEAR" : "GRAB LOST", {}, true};
  if (frame.kind == Kind::no_cam) return {0, "AIM NO CAM", {}, false};
  if (frame.kind == Kind::no_pin) return {0, "AIM NO PIN", {}, false};

  const int error = frame.center_x - image_center_x;
  const char* piece = "PIN";
  if (frame.kind == Kind::pair) piece = "C+P";
  if (frame.kind == Kind::uncertain) piece = "C+P?";
  const AimReadout readout{piece, error};
  if (std::abs(error) <= deadband_px) return {0, "AIM CENTER", readout, false};
  const float turn = std::min(max_turn_pct, (std::abs(error) - deadband_px) * turn_pct_per_px);
  if (error > 0) return {turn, "AIM RIGHT", readout, false};
  return {-turn, "AIM LEFT", readout, false};
}
} // namespace pin_aim
