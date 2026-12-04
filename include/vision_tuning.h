#pragma once

// Camera coordinates: X increases right, Y down. Measure Y with the open jaws
// correctly positioned at pickup depth. These are starting values for the robot.
namespace vision_tuning {
constexpr bool calibration_only = false; // true: show grip coordinates, use R1/L1 by hand; no auto movement or close.
constexpr bool color_assist = true;
struct PinColor { int id, red, green, blue; float hue_range, saturation_range; };
// Trial RGB signatures. Replace with colordesc values from the AI Vision Utility under field lighting.
constexpr PinColor pin_colors[] = {{1, 200, 45, 40, 10, 0.20f},
                                   {2, 40, 80, 200, 10, 0.20f},
                                   {3, 220, 185, 40, 10, 0.20f}};
// On acquisition, this much horizontal error halves a candidate's area score.
constexpr int pickup_bias_px = 80; // Larger values favor apparent size over alignment.
static_assert(pickup_bias_px > 0, "Invalid pickup bias");
constexpr int color_min_area = 48;
constexpr int acquire_score = 60; // First sighting can steer at the provisional speed limit.
constexpr int retain_score = 50;  // Only the same Pin near its last observed X.
constexpr unsigned track_hold_ms = 350; // Remember coordinates during valid empty snapshots.
static_assert(retain_score > 0 && retain_score <= acquire_score && acquire_score <= 100, "Invalid Pin confidence");
// At pickup depth, put a Pin between the jaws and enter displayed X minus 160.
constexpr int claw_x_offset_px = -15; // Trial for a right-mounted camera; negative shifts the aim line left.
constexpr int pin_target_y = 150;
constexpr int cup_rim_target_y = 170;
constexpr float pin_grip_fraction = 0.50f; // From top (0) to bottom (1) of the Pin box.
constexpr unsigned lift_color_bridge_ms = 220; // Max time since a confirmed AI grip row.
constexpr int color_vertical_step_px = 65; // Maximum vertical motion between matching patches.
constexpr unsigned lift_predict_ms = 180; // Upward continuation after the last observed grip row.
constexpr int lift_predict_min_step_px = 2; // Two consecutive upward steps (three confirmed rows).
constexpr int lift_predict_max_px = 30;      // Maximum extrapolation beyond the last observed row.
constexpr float lift_predict_max_pct = 20;  // Upward-only speed while the target is missing.
constexpr int lift_deadband_px = 5;
constexpr float lift_min_pct = 16;
constexpr float lift_max_pct = 35;
constexpr float lift_gain = 0.65f; // Extra percent per pixel beyond the deadband.
constexpr int lift_sign = 1;      // +1: upright camera, target above line -> raise.
constexpr int turn_sign = 1;      // Change to -1 only if a fixed target consistently turns away.
// Limits for automatic steering only. Temperatures are team tuning values in Celsius.
constexpr unsigned turn_budget_ms = 1800;
constexpr float turn_hot_c = 50;
constexpr float turn_resume_c = 45;
static_assert(turn_resume_c < turn_hot_c && turn_budget_ms > 0, "Invalid steering protection");
constexpr float turn_pct_per_px = 0.30f;
constexpr float min_turn_pct = 10;
constexpr float first_turn_limit_pct = 14;
constexpr float max_turn_pct = 28;
constexpr int far_pin_span_px = 48; // Longest side of the AI box.
constexpr float far_turn_limit_pct = 16;
constexpr float turn_rise_pct_per_s = 75; // Only limits acceleration; stopping is immediate.
constexpr unsigned turn_brake_lookahead_ms = 70;
constexpr int deadband_px = 8;
static_assert(pin_target_y >= 0 && pin_target_y <= 240 && cup_rim_target_y >= 0 && cup_rim_target_y <= 240, "Y outside image");
static_assert(pin_grip_fraction >= 0 && pin_grip_fraction <= 1 && lift_deadband_px >= 0, "Invalid grip settings");
static_assert(lift_min_pct > 0 && lift_min_pct <= lift_max_pct && lift_max_pct <= 100 && lift_gain >= 0, "Invalid lift speeds");
static_assert(lift_predict_ms > 0 && lift_predict_ms <= track_hold_ms && lift_predict_min_step_px > 0 &&
              lift_predict_max_px > 0 && lift_predict_max_pct > 0 && lift_predict_max_pct <= lift_max_pct,
              "Invalid lift prediction limits");
static_assert((lift_sign == 1 || lift_sign == -1) && (turn_sign == 1 || turn_sign == -1), "Use +1 or -1 for direction");
}
