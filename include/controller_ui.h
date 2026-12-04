#pragma once
#include <stdio.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include "pin_aim.h"

namespace controller_ui {
constexpr int columns = 19;
constexpr int row_count = 3;
constexpr int close_notice_ms = 1500;
struct Screen {
  char rows[row_count][columns + 1] = {};
};

struct Input {
  const char* drive;
  pin_aim::AimReadout aim;
  bool armed, closed;
  long lift_deg, lift_c;
  bool tip_enabled;
  long tip_count, pitch, roll;
  const char* recorder;
  float heading_deg; // Scale-corrected IMU rotation, NaN while unavailable.
  int camera_port;
  float pose_x, pose_y; // Odom inches after Y zeroes the pose; NaN before.
};

// The close command lasts one driver tick. Keep its cause visible after
// steering has returned to the driver and until the next pickup or opening.
class CloseNotice {
 public:
  void start(double now, const char* status) {
    reason_ = std::strcmp(status, "GRAB NEAR") == 0 ? "Auto close: near" : "Auto close: lost";
    until_ = now + close_notice_ms;
  }
  void clear() { reason_ = nullptr; }
  const char* at(double now) const { return now < until_ ? reason_ : nullptr; }

 private:
  const char* reason_ = nullptr;
  double until_ = 0;
};

inline void pin_scale(char (&row)[columns + 1], int error) {
  std::strcpy(row, "L........|........R");
  constexpr int center = columns / 2;
  const int span = error < 0 ? pin_aim::claw_target_x : 320 - pin_aim::claw_target_x;
  const int distance = std::min(span, std::abs(error));
  if (distance <= pin_aim::deadband_px) {
    row[center] = '*';
    return;
  }
  // Split each side into eight bins. Reserve center for the steering deadband.
  const int step = 1 + (distance - pin_aim::deadband_px - 1) * (center - 1)
                   / (span - pin_aim::deadband_px);
  row[center + (error < 0 ? -step : step)] = 'o';
}

inline Screen render(const Input& in, const char* close_reason) {
  Screen out;
  const char* mode = "IDLE";
  const char* detail = nullptr;
  char values[40];
  const bool correcting = std::strcmp(in.drive, "TIP ASSIST") == 0;
  if (correcting) mode = "TIP";
  else if (std::strcmp(in.drive, "COAST") == 0) mode = "CAL";
  else if (std::strcmp(in.drive, "BRAKE") == 0) mode = "BRAKE";
  else if (std::strcmp(in.drive, "BRAKE REC") == 0) mode = "REC BRK";
  else if (in.armed) {
    mode = vision_tuning::calibration_only ? "AIM CAL" : "AIM ON";
    if (std::strcmp(in.drive, "AIM HOT") == 0) detail = "Drive hot: steer";
    else if (std::strcmp(in.drive, "AIM LIMIT") == 0) detail = "Turn limit: steer";
    else if (std::strcmp(in.drive, "AIM PREDICT") == 0) detail = "Predicting lift up";
    else if (in.aim.piece) {
      const int x = pin_aim::claw_target_x + in.aim.x_error;
      if (in.aim.center_y < 0) snprintf(values, sizeof(values), "%s X%d Y--", in.aim.piece, x);
      else snprintf(values, sizeof(values), "%s X%d Y%d", in.aim.piece, x, in.aim.center_y);
      detail = values;
    } else if (std::strcmp(in.drive, "AIM NO CAM") == 0) {
      snprintf(values, sizeof(values), "Check cam port %d", in.camera_port);
      detail = values;
    } else if (std::strcmp(in.drive, "AIM READ ERR") == 0) detail = "Camera read failed";
    else if (std::strcmp(in.drive, "AIM RELOCK") == 0) detail = "Reacquiring Pin";
    else if (std::strcmp(in.drive, "AIM NO PIN") == 0) detail = "Searching for Pin";
    else if (std::strcmp(in.drive, "AIM WAIT") == 0) detail = "Acquiring target";
    else {
      mode = "PAUSED";
      detail = "Stick owns steering";
    }
  } else {
    if (close_reason && in.closed) detail = close_reason;
    if (std::strcmp(in.drive, "DRIVE") == 0) mode = "DRIVE";
  }
  char heading[5] = "H---";
  if (std::isfinite(in.heading_deg)) {
    const int degrees = static_cast<int>(lround(fmod(in.heading_deg, 360.0)));
    snprintf(heading, sizeof(heading), "H%03d", (degrees + 360) % 360);
  }
  snprintf(out.rows[0], sizeof(out.rows[0]), "%-7.7s %s %6s", mode, heading, in.closed ? "CLOSED" : "OPEN");
  if (!detail) {
    snprintf(values, sizeof(values), "Lift %lddeg  %ldC", in.lift_deg, in.lift_c);
    detail = values;
  }
  snprintf(out.rows[1], sizeof(out.rows[1]), "%-19.19s", detail);

  const char* footer = in.recorder;
  if (!footer || footer[std::strspn(footer, " ")] == '\0') {
    if (in.armed && in.tip_enabled && !correcting) {
      footer = "UP Cancel    X Claw";
      if (in.aim.piece) {
        pin_scale(out.rows[2], in.aim.x_error);
        return out;
      }
    } else if (std::isfinite(in.pose_x) && std::isfinite(in.pose_y)) {
      snprintf(values, sizeof(values), "X%+6.1f Y%+6.1f", in.pose_x, in.pose_y);
      footer = values;
    } else {
      snprintf(values, sizeof(values), "%s x%ld P%+ld R%+ld", in.tip_enabled ? "ON" : "OFF",
                    in.tip_count, in.pitch, in.roll);
      footer = values;
    }
  }
  snprintf(out.rows[2], sizeof(out.rows[2]), "%-19.19s", footer);
  return out;
}
} // namespace controller_ui
