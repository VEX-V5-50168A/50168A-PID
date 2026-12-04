#include "vex.h"
#include "pin_aim.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <strings.h>

namespace pin_aim {
namespace {
using namespace vision_tuning;
constexpr int min_score = 60;
constexpr int evidence_score = 45; // Weak neighboring detections can make the Cup label uncertain.
constexpr int max_objects = 24;
constexpr uint32_t poll_ms = 30;
constexpr uint32_t max_age_ms = 150;
constexpr int close_pin_span_px = 120; // Starting value: measure the Pin box at the jaws on the robot.
constexpr int missing_frames_to_close = 5;

constexpr uint32_t loss_grace_ms = 400;
constexpr int loss_close_span_px = 90;

enum class Kind : uint8_t { wait, no_cam, read_error, no_pin, relock, single, pair, uncertain, color };
enum class Pickup : uint8_t { none, near, lost };
struct Frame {
  uint32_t session, read_ms, captured_ms, lift_seen_ms;
  int16_t center_x;
  int16_t center_y;
  Kind kind : 4;
  Pickup pickup : 4;
  bool provisional;
  bool held;
  bool pause_reversal;
  float lift_pct, turn_pct;
};
// Only the frame copy holds this mutex. Snapshot I/O stays outside the driver loop.
vex::mutex frame_mutex;
Frame latest{};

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

int match_radius(int span) { return std::max(20, std::min(48, span / 2)); }

float pickup_score(const aivision::object& obj) {
  const int error = std::abs(obj.centerX - claw_target_x);
  return static_cast<float>(obj.width * obj.height) / (pickup_bias_px + error);
}

int select_pin(int count, int locked_id, int last_x, bool prefer_track_only) {
  int best = -1, tracked = -1;
  int best_shift = 321;
  float best_score = -1;
  for (int i = 0; i < count; ++i) {
    const auto& obj = PinCamera.objects[i];
    if (!valid_box(obj, retain_score) || !is_pin(obj)) continue;
    const int shift = std::abs(obj.centerX - last_x);
    if (obj.id == locked_id && shift <= match_radius(std::max(obj.width, obj.height)) &&
        shift < best_shift) {
      tracked = i;
      best_shift = shift;
    }
    if (obj.score < acquire_score) continue;
    const float score = pickup_score(obj);
    if (score > best_score) {
      best = i;
      best_score = score;
    }
  }
  return tracked >= 0 || prefer_track_only ? tracked : best;
}

// Color coordinates follow the faster color processor. Anchor a colored patch
// to the AI box center so an off-center stripe does not shift the claw's aim.
struct ColorTrack {
  int id = 0, x = 0, y = 0, offset = 0, model_x = -1;
  uint32_t seen = 0, grip_seen = 0;
  int grip_offset_y = 0;
  bool grip_valid = false;
};

int select_color(int count, const ColorTrack& previous, int model_x, int model_y,
                 int half_width, int half_height) {
  int best = -1, best_distance = 1000000;
  float best_score = -1;
  for (int i = 0; i < count; ++i) {
    const auto& blob = PinCamera.objects[i];
    if (!blob.exists || blob.width < 3 || blob.height < 3 ||
        blob.width * blob.height < color_min_area || blob.width > 150 || blob.height > 200) continue;
    bool configured = false;
    for (const auto& signature : pin_colors) configured |= blob.id == signature.id;
    if (!configured) continue;
    if (model_x >= 0 && (std::abs(blob.centerX - model_x) > half_width + 5 ||
                         std::abs(blob.centerY - model_y) > half_height + 5)) continue;
    if (previous.id && (blob.id != previous.id || std::abs(blob.centerX - previous.x) > 45 ||
                        std::abs(blob.centerY - previous.y) > color_vertical_step_px)) continue;
    if (!previous.id && model_x < 0) {
      const float score = pickup_score(blob);
      if (score > best_score) { best = i; best_score = score; }
      continue;
    }
    const int dx = blob.centerX - (previous.id ? previous.x : model_x >= 0 ? model_x : claw_target_x);
    const int dy = previous.id ? blob.centerY - previous.y : model_x >= 0 ? blob.centerY - model_y : 0;
    const int distance = dx * dx + dy * dy;
    if (distance < best_distance) { best = i; best_distance = distance; }
  }
  return best;
}

float lift_command(int error) {
  const int excess = std::abs(error) - lift_deadband_px;
  if (excess <= 0) return 0;
  const float speed = std::min(lift_max_pct, lift_min_pct + lift_gain * excess);
  return (error > 0 ? speed : -speed) * lift_sign;
}

// Only measured grip rows build this history. Two consecutive upward steps
// reject stationary detections and single-frame noise; predictions never feed it.
struct LiftTrend {
  int y = -1, up_steps = 0;
  uint32_t seen = 0;
  float up_px_per_ms = 0;

  void observe(int row, uint32_t now) {
    const uint32_t elapsed = now - seen;
    const int rise = y - row;
    if (y >= 0 && elapsed > 0 && elapsed <= max_age_ms &&
        rise >= lift_predict_min_step_px && rise <= color_vertical_step_px) {
      const float rate = static_cast<float>(rise) / elapsed;
      up_px_per_ms = up_steps ? std::min(up_px_per_ms, rate) : rate;
      up_steps = std::min(2, up_steps + 1);
    } else {
      up_steps = 0;
      up_px_per_ms = 0;
    }
    y = row;
    seen = now;
  }

  int predicted_row(uint32_t now) const {
    const uint32_t age = now - seen;
    if (up_steps < 2 || age == 0 || age >= lift_predict_ms) return -1;
    const float rise = std::min(static_cast<float>(lift_predict_max_px), up_px_per_ms * age);
    return std::max(0, y - static_cast<int>(std::lround(rise)));
  }
};

// Infer the visible rim on the side of the Cup facing the Pin.
enum class Relation { separate, unclear, joined };
Relation cup_relation(const aivision::object& pin, const aivision::object& cup, int* rim_y = nullptr) {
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
  if (rim_y) *rim_y = static_cast<int>(std::lround(cup.centerY + 0.5f * length * dy / distance));
  return Relation::joined;
}

Kind describe_pin(int pin_index, int count, int& grip_y) {
  const auto& pin = PinCamera.objects[pin_index];
  grip_y = -1;
  int rim_y = -1, partner = -1;
  for (int i = 0; i < count; ++i) {
    const auto& cup = PinCamera.objects[i];
    if (cup.id != 4 || !valid_box(cup, evidence_score) || !label_ends_with(cup.className, "cup")) continue;
    const Relation relation = cup_relation(pin, cup, &rim_y);
    if (relation == Relation::separate) continue;
    if (partner >= 0 || relation == Relation::unclear || cup.score < min_score) return Kind::uncertain;
    partner = i;
  }
  if (partner < 0) {
    grip_y = static_cast<int>(std::lround(pin.centerY + (pin_grip_fraction - 0.5f) * pin.height));
    return Kind::single;
  }
  for (int i = 0; i < count; ++i) {
    const auto& other = PinCamera.objects[i];
    if (i != pin_index && valid_box(other, evidence_score) && is_pin(other) &&
        cup_relation(other, PinCamera.objects[partner]) != Relation::separate) return Kind::uncertain;
  }
  grip_y = rim_y;
  return Kind::pair;
}
} // namespace

void poll_camera(uint32_t session) {
  struct Track {
    int id = -1, x = 0;
    bool locked = false, near = false, loss_close_allowed = false;
    uint32_t last_seen = 0;
    int missing = 0;
    int last_turn_error = 0;
    bool braking = false;
    uint32_t brake_started = 0;
    float last_turn_pct = 0;
    int turn_side = 0, pending_side = 0;
    Kind visible_kind = Kind::wait;
    int y = -1;
    int pin_y = -1, half_width = 0, half_height = 0;
    ColorTrack color;
    LiftTrend lift_trend;
    Kind grip_kind = Kind::wait;
  };
  static Track track;
  static uint32_t last_session = 0;
  static bool configured = false;
  static uint32_t last_idle_probe = 0;
  static bool probed_idle = false;
  static uint32_t last_read_ms = 0;
  const bool new_session = session != last_session;
  if (new_session) {
    track = {};
    last_session = session;
  }
  const uint32_t now = timer::system();
  // Warm up the camera before Up. Never publish detections from idle time.
  if (!session && probed_idle && now - last_idle_probe < 200) return;
  const uint32_t elapsed = now - last_read_ms;
  if (session && !new_session && elapsed < poll_ms) return;
  const bool installed = PinCamera.installed();
  if (!installed) configured = false;
  else if (!configured) {
    PinCamera.modelDetection(true);
    if (color_assist) {
      PinCamera.colorDetection(true);
      for (const auto& c : pin_colors)
        PinCamera.set(aivision::colordesc(c.id, c.red, c.green, c.blue, c.hue_range, c.saturation_range));
    }
    configured = true;
  }
  if (!session) {
    probed_idle = true;
    last_idle_probe = now;
    return;
  }
  last_read_ms = now;
  if (elapsed > max_age_ms || (track.id >= 0 && !track.locked && now - track.last_seen > track_hold_ms)) track = {};

  Frame frame{};
  frame.session = session;
  frame.read_ms = frame.captured_ms = now;
  frame.kind = Kind::no_cam;
  if (installed) {
    const int found = PinCamera.takeSnapshot(aivision::ALL_AIOBJS, max_objects);
    const int count = std::min(found, max_objects);
    // During a brief dropout, a different Pin crossing the midline must not steal the lock.
    const bool recovering = track.locked && track.missing && now - track.last_seen <= track_hold_ms;
    const int index = select_pin(count, track.id, track.x, recovering);
    bool confirmed_row = false;
    if (found < 0) {
      frame.kind = Kind::read_error;
    } else if (index < 0) {
      frame.kind = Kind::no_pin;
      track.near = false;
      if (track.locked) {
        if (track.missing < missing_frames_to_close) ++track.missing;
        frame.kind = Kind::relock;
        if (track.missing >= missing_frames_to_close && now - track.last_seen >= loss_grace_ms) {
          if (!calibration_only && track.loss_close_allowed) frame.pickup = Pickup::lost;
          else { frame.kind = Kind::no_pin; track = {}; }
        }
      }
      // Keep the last readout through a brief valid miss. A bounded upward
      // prediction may be added below only when both visual sources miss.
      if (track.visible_kind != Kind::wait && now - track.last_seen <= track_hold_ms) {
        frame.held = true;
        frame.kind = track.visible_kind;
        frame.center_x = track.x;
        frame.center_y = track.y;
        frame.read_ms = track.last_seen;
      }
    } else {
      const auto& pin = PinCamera.objects[index];
      frame.center_x = pin.centerX;
      const int span = std::max(pin.width, pin.height);
      const int tolerance = match_radius(span);
      const bool same_pin = pin.id == track.id && std::abs(frame.center_x - track.x) <= tolerance;
      int grip_y;
      const Kind kind = describe_pin(index, count, grip_y);
      frame.center_y = grip_y;
      frame.provisional = track.id < 0;
      frame.kind = (same_pin || frame.provisional) ? kind : Kind::wait;
      const int height_error = (kind == Kind::pair ? cup_rim_target_y : pin_target_y) - grip_y;
      const bool valid_grip = grip_y >= 0 && grip_y <= 240 && pin.score >= min_score;
      const bool height_aligned = valid_grip && std::abs(height_error) <= lift_deadband_px;
      const bool aligned = height_aligned && std::abs(frame.center_x - claw_target_x) <= deadband_px;
      const bool confirmed_grip = same_pin && track.grip_kind == kind;
      confirmed_row = confirmed_grip && valid_grip;
      if (confirmed_row) {
        frame.lift_pct = lift_command(height_error);
        if (track.missing) track.lift_trend = {}; // Do not measure motion across a dropout.
        track.lift_trend.observe(grip_y, now);
      } else {
        track.color.grip_valid = false;
        track.lift_trend = {};
      }
      const bool near = aligned && span >= close_pin_span_px;
      if (!calibration_only && confirmed_grip && track.near && near) frame.pickup = Pickup::near;
      track.grip_kind = kind;
      if (!same_pin) {
        track.braking = false;
        track.last_turn_pct = 0;
        track.color = {};
        track.pending_side = 0;
      }
      track.pin_y = pin.centerY;
      track.half_width = pin.width / 2;
      track.half_height = pin.height / 2;
      track.id = pin.id;
      track.x = frame.center_x;
      track.y = frame.center_y;
      track.visible_kind = frame.kind;
      track.last_seen = now;
      track.loss_close_allowed = confirmed_grip && aligned && span >= loss_close_span_px;
      track.locked = same_pin;
      track.near = near;
      track.missing = 0;
    }
    if (color_assist && found >= 0 && frame.kind != Kind::wait && frame.pickup == Pickup::none) {
      auto& color = track.color;
      if (now - color.seen > max_age_ms) color = {};
      const bool has_anchor = track.id >= 0;
      const int colors = PinCamera.takeSnapshot(aivision::ALL_COLORS, max_objects);
      if (colors < 0) track.lift_trend = {}; // A failed source is not a valid visual dropout.
      // The lift moves the camera. During a model miss, follow the same
      // fresh patch from its last position instead of the stationary old box.
      const bool following_patch = index < 0 && color.id && color.model_x >= 0;
      const int blob_index = select_color(std::min(colors, max_objects), color, has_anchor && !following_patch ? track.x : -1,
                                          track.pin_y, track.half_width, track.half_height);
      if (blob_index >= 0) {
        const auto& blob = PinCamera.objects[blob_index];
        if (index >= 0 && (!color.id || color.model_x != track.x)) {
          color.offset = track.x - blob.centerX;
          color.model_x = track.x;
        }
        if (confirmed_row) {
          color.grip_valid = true;
          color.grip_seen = now;
          color.grip_offset_y = track.y - blob.centerY;
        }
        color.id = blob.id;
        color.x = blob.centerX;
        color.y = blob.centerY;
        color.seen = now;
        frame.center_x = std::max(0, std::min(320, color.x + color.offset));
        if (index < 0) {
          frame.kind = Kind::color;
          frame.center_y = -1;
          const int estimated_y = blob.centerY + color.grip_offset_y;
          if (color.grip_valid && now - color.grip_seen <= lift_color_bridge_ms &&
              estimated_y >= 0 && estimated_y <= 240) {
            frame.center_y = estimated_y;
            const int target = track.grip_kind == Kind::pair ? cup_rim_target_y : pin_target_y;
            frame.lift_pct = lift_command(target - estimated_y);
            track.lift_trend.observe(estimated_y, now);
            if (frame.lift_pct != 0 || std::abs(frame.center_x - claw_target_x) > deadband_px)
              track.loss_close_allowed = false;
          } else track.lift_trend = {};
          frame.provisional = true;
          frame.held = false;
          frame.read_ms = now;
        }
      } else if (index >= 0) color.grip_valid = false;
    }
    if (!calibration_only && found >= 0 && index < 0 && frame.held && frame.pickup == Pickup::none) {
      const int predicted_y = track.lift_trend.predicted_row(now);
      if (predicted_y >= 0) {
        const int target = track.grip_kind == Kind::pair ? cup_rim_target_y : pin_target_y;
        frame.lift_pct = std::max(0.0f, std::min(lift_predict_max_pct, lift_command(target - predicted_y)));
        if (frame.lift_pct > 0) {
          frame.center_y = predicted_y;
          frame.lift_seen_ms = track.lift_trend.seen;
          track.loss_close_allowed = false; // Predicted alignment cannot justify closing the claw.
        }
      }
    }
    if (index >= 0 || frame.kind == Kind::color) {
      if (!frame.held) {
        // A crossing stops the previous turn immediately. Only two camera
        // samples on the new side may command the opposite wheel voltages.
        const int error = frame.center_x - claw_target_x;
        const int side = std::abs(error) <= deadband_px ? 0 : (error > 0 ? 1 : -1);
        if (side && track.turn_side && side != track.turn_side &&
            track.pending_side != side) {
          track.pending_side = side;
          frame.pause_reversal = true;
        } else {
          track.pending_side = 0;
          if (side && frame.kind != Kind::wait) track.turn_side = side;
        }
      } else track.pending_side = 0;
    } else track.pending_side = 0;
  }
  const bool fresh_target = frame.kind == Kind::single || frame.kind == Kind::pair ||
                            frame.kind == Kind::uncertain || frame.kind == Kind::color;
  const int error = frame.center_x - claw_target_x;
  const int excess = std::abs(error) - deadband_px;
  if (fresh_target && !frame.held && !frame.pause_reversal && frame.pickup == Pickup::none && excess > 0) {
    float cap = frame.provisional ? first_turn_limit_pct : max_turn_pct;
    if (2 * std::max(track.half_width, track.half_height) <= far_pin_span_px)
      cap = std::min(cap, far_turn_limit_pct);
    float desired = std::min(cap, min_turn_pct + excess * turn_pct_per_px);
    if (track.braking && (error != track.last_turn_error || now - track.brake_started >= turn_brake_lookahead_ms))
      track.braking = false;
    if (track.last_turn_pct > 0 && error * track.last_turn_error > 0) {
      const int closing_px = std::max(0, std::abs(track.last_turn_error) - std::abs(error));
      // Reduce drive before reaching the deadband when successive sightings approach it.
      const float remaining = excess - closing_px * static_cast<float>(turn_brake_lookahead_ms) / elapsed;
      desired *= std::max(0.0f, remaining / excess);
      if (remaining <= 0) { track.braking = true; track.brake_started = now; }
    }
    const float rise_limit = track.last_turn_pct > 0
        ? track.last_turn_pct + turn_rise_pct_per_s * std::min(elapsed, poll_ms * 2) / 1000.0f
        : first_turn_limit_pct;
    frame.turn_pct = track.braking ? 0 : std::min(desired, rise_limit);
  } else track.braking = false;
  track.last_turn_pct = frame.turn_pct;
  track.last_turn_error = error;
  if (frame.kind == Kind::no_cam || frame.kind == Kind::read_error) {
    configured = false;
    track = {};
  }
  frame_mutex.lock();
  latest = frame;
  frame_mutex.unlock();
}

Steering steering(UpAction action, uint32_t session, float manual_turn_pct, bool hard_brake) {
  if (action != UpAction::aim || manual_turn_pct != 0 || hard_brake)
    return {manual_turn_pct, nullptr, {}, 0, false};
  frame_mutex.lock();
  const Frame frame = latest;
  frame_mutex.unlock();
  const uint32_t now = timer::system();
  const uint32_t age = now - frame.read_ms;
  if (!session || age > (frame.held ? track_hold_ms : max_age_ms) || frame.session != session || frame.kind == Kind::wait)
    return {0, "AIM WAIT", {}, 0, false};
  if (frame.pickup != Pickup::none) return {0, frame.pickup == Pickup::near ? "GRAB NEAR" : "GRAB LOST", {}, 0, true};
  if (frame.kind == Kind::no_cam) return {0, "AIM NO CAM", {}, 0, false};
  if (frame.kind == Kind::read_error) return {0, "AIM READ ERR", {}, 0, false};
  if (frame.kind == Kind::relock) return {0, "AIM RELOCK", {}, 0, false};
  if (frame.kind == Kind::no_pin) return {0, "AIM NO PIN", {}, 0, false};

  const int error = frame.center_x - claw_target_x;
  const char* piece = "PIN";
  if (frame.kind == Kind::color) piece = "COLOR";
  if (frame.kind == Kind::pair) piece = "C+P";
  if (frame.kind == Kind::uncertain) piece = "C+P?";
  const AimReadout readout{piece, error, frame.center_y};
  if (calibration_only || frame.pause_reversal) return {0, "AIM HOLD", readout, 0, false};
  if (frame.held) {
    const bool predict = frame.lift_pct > 0 && now - frame.lift_seen_ms < lift_predict_ms &&
        now - frame.captured_ms <= max_age_ms;
    return {0, predict ? "AIM PREDICT" : "AIM HOLD", readout, predict ? frame.lift_pct : 0, false};
  }
  if (std::abs(error) <= deadband_px) return {0, "AIM CENTER", readout, frame.lift_pct, false};
  const float turn = frame.turn_pct;
  if (!turn) return {0, "AIM HOLD", readout, frame.lift_pct, false};
  if (error > 0) return {turn * turn_sign, "AIM RIGHT", readout, frame.lift_pct, false};
  return {-turn * turn_sign, "AIM LEFT", readout, frame.lift_pct, false};
}
} // namespace pin_aim
