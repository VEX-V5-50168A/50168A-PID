#include "vex.h"
#include "pin_aim.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <strings.h>

namespace pin_aim {
namespace {
struct Point { int x, y; };
// Image coordinates of the intended grip point with the jaws in pickup position.
constexpr Point single_pin_sight{160, 120};
constexpr Point cup_rim_sight{160, 120};
constexpr int deadband_px = 8;
constexpr float turn_pct_per_px = 0.30f;
constexpr float max_turn_pct = 20.0f;
constexpr int min_score = 65;
constexpr int evidence_score = 40; // A weak neighbor can veto a grip but cannot authorize one.
constexpr int max_objects = 24;
constexpr uint32_t poll_ms = 50;
constexpr uint32_t max_age_ms = 150;

enum class Kind : uint8_t { wait, no_cam, no_pin, check, single, pair };
struct Frame {
  uint32_t read_ms;
  int16_t grip_x;
  uint8_t grip_y;
  Kind kind;
};
static_assert(sizeof(Frame) == 8, "Keep driver and camera tasks on one atomic sample");
std::atomic<Frame> latest{Frame{0, 0, 0, Kind::wait}};

bool is_grip(Kind kind) { return kind == Kind::single || kind == Kind::pair; }
Point sight(Kind kind) { return kind == Kind::pair ? cup_rim_sight : single_pin_sight; }

struct Candidate {
  Kind kind;
  Point grip;
  Point pin;
  int pin_id;
  int pin_span;
};

bool same_target(const Candidate& a, const Candidate& b) {
  const int tolerance = std::max(12, std::min(36, b.pin_span / 2));
  return a.kind == b.kind && a.pin_id == b.pin_id &&
      std::abs(a.pin.x - b.pin.x) <= tolerance && std::abs(a.pin.y - b.pin.y) <= tolerance &&
      std::abs(a.grip.x - b.grip.x) <= tolerance && std::abs(a.grip.y - b.grip.y) <= tolerance;
}

bool label_ends_with(const char* label, const char* suffix) {
  if (!label) return false;
  const size_t length = std::strlen(label), n = std::strlen(suffix);
  return length >= n && strcasecmp(label + length - n, suffix) == 0;
}

enum class Relation { separate, unclear, joined };

Relation locate_rim(const aivision::object& pin, const aivision::object& cup, Point& rim) {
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

  // The near end of the Cup along its axis is the lip where the Pin emerges.
  // A cropped Cup would move this estimate away from the physical lip.
  if (cup.centerX * 2 <= cup.width || (320 - cup.centerX) * 2 <= cup.width ||
      cup.centerY * 2 <= cup.height || (240 - cup.centerY) * 2 <= cup.height)
    return Relation::unclear;
  const float rim_fraction = 0.5f * length / distance;
  rim = {static_cast<int>(std::lround(cup.centerX + dx * rim_fraction)),
         static_cast<int>(std::lround(cup.centerY + dy * rim_fraction))};
  if (rim.x < 0 || rim.x > 320 || rim.y < 0 || rim.y > 240) return Relation::unclear;
  return Relation::joined;
}

Candidate select_grip(int count) {
  // Indices refer to one snapshot. Count potential partners on both sides before
  // selecting the driver's target, so a stack or a second nearby Pin cannot claim the same Cup.
  struct PinMatch { int index, neighbors, cup_slot; Relation relation; Point rim; };
  struct CupMatch { int index, neighbors; };
  PinMatch pins[max_objects]{};
  CupMatch cups[max_objects]{};
  int pin_count = 0, cup_count = 0;
  for (int i = 0; i < count && i < max_objects; ++i) {
    const auto& obj = PinCamera.objects[i];
    if (!obj.exists || obj.score < evidence_score || obj.width <= 0 || obj.height <= 0 ||
        obj.centerX < 0 || obj.centerX > 320 || obj.centerY < 0 || obj.centerY > 240) continue;
    if (obj.id >= 0 && obj.id <= 3 && label_ends_with(obj.className, "pin"))
      pins[pin_count++].index = i;
    else if (obj.id == 4 && label_ends_with(obj.className, "cup"))
      cups[cup_count++].index = i;
  }
  for (int p = 0; p < pin_count; ++p) {
    auto& match = pins[p];
    for (int c = 0; c < cup_count; ++c) {
      const Relation relation = locate_rim(PinCamera.objects[match.index], PinCamera.objects[cups[c].index], match.rim);
      if (relation == Relation::separate) continue;
      ++match.neighbors;
      ++cups[c].neighbors;
      match.cup_slot = c;
      match.relation = relation;
    }
  }

  Candidate best{Kind::no_pin, {}, {}, -1, 0};
  int best_error = 321, best_area = 0;
  for (int p = 0; p < pin_count; ++p) {
    const auto& match = pins[p];
    const auto& pin = PinCamera.objects[match.index];
    if (pin.score < min_score) continue;
    const Point pin_center{pin.centerX, pin.centerY};
    Point grip = pin_center;
    Kind kind = Kind::single;
    if (match.neighbors > 0) {
      const auto& cup = cups[match.cup_slot];
      if (match.neighbors == 1 && cup.neighbors == 1 && match.relation == Relation::joined &&
          PinCamera.objects[cup.index].score >= min_score) {
        kind = Kind::pair;
        grip = match.rim;
      } else {
        kind = Kind::check;
      }
    }
    const int error = std::abs(grip.x - sight(kind).x), area = pin.width * pin.height;
    if (error < best_error || (error == best_error && area > best_area)) {
      best = {kind, grip, pin_center, pin.id, std::max(pin.width, pin.height)};
      best_error = error;
      best_area = area;
    }
  }
  return best;
}
} // namespace

void poll_camera(bool up_down) {
  static bool model_enabled = false;
  static uint32_t last_read_ms = 0;
  static Candidate previous{};
  if (!up_down) {
    model_enabled = false;
    previous = {};
    return;
  }
  const uint32_t now = timer::system();
  const uint32_t elapsed = now - last_read_ms;
  if (elapsed < poll_ms) return;
  last_read_ms = now;

  Frame frame{now, 0, 0, Kind::no_cam};
  const bool connected = PinCamera.installed();
  if (connected) {
    if (!model_enabled) PinCamera.modelDetection(true);
    const Candidate target = select_grip(PinCamera.takeSnapshot(aivision::ALL_AIOBJS, max_objects));
    frame.kind = target.kind;
    if (is_grip(target.kind)) {
      if (elapsed <= max_age_ms && same_target(previous, target)) {
        frame.grip_x = static_cast<int16_t>(target.grip.x);
        frame.grip_y = static_cast<uint8_t>(target.grip.y);
      } else {
        frame.kind = Kind::wait;
      }
    }
    previous = target;
  } else {
    previous = {};
  }
  model_enabled = connected;
  latest.store(frame, std::memory_order_relaxed);
}

Steering steering(UpAction action, uint32_t pressed_ms, float manual_turn_pct, bool hard_brake) {
  if (action != UpAction::aim || manual_turn_pct != 0 || hard_brake)
    return {manual_turn_pct, nullptr, {}};
  const Frame frame = latest.load(std::memory_order_relaxed);
  const uint32_t now = timer::system();
  const uint32_t age = now - frame.read_ms;
  if (age > max_age_ms || age > now - pressed_ms || frame.kind == Kind::wait) return {0, "AIM WAIT", {}};
  if (frame.kind == Kind::no_cam) return {0, "AIM NO CAM", {}};
  if (frame.kind == Kind::no_pin) return {0, "AIM NO PIN", {}};
  if (frame.kind == Kind::check) return {0, "AIM CHECK", {}};

  const Point reference = sight(frame.kind);
  const GripOffset offset{true, frame.grip_x - reference.x, frame.grip_y - reference.y};
  const bool pair = frame.kind == Kind::pair;
  if (std::abs(offset.x) <= deadband_px) return {0, pair ? "C+P X OK" : "PIN X OK", offset};
  const float turn = std::min(max_turn_pct, (std::abs(offset.x) - deadband_px) * turn_pct_per_px);
  if (offset.x > 0) return {turn, pair ? "C+P RIGHT" : "PIN RIGHT", offset};
  return {-turn, pair ? "C+P LEFT" : "PIN LEFT", offset};
}
} // namespace pin_aim
