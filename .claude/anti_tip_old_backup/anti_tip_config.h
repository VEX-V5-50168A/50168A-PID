#pragma once

// Tuning values: rebuild/upload after editing. Brain menu toggles manual assistance.
namespace anti_tip_config {
constexpr bool allow_enable = true; // Allow the Brain switch; startup state remains OFF.
constexpr bool use_roll = false;      // false = pitch; true = roll (sideways-mounted IMU).
constexpr float forward_tip_sign = 1; // +1 or -1: nose DOWN must produce positive tilt.

// Experimental starting values, NOT tuned for this robot. I is deliberately zero.
constexpr float kp = 0.18f;           // V / degree outside deadband.
constexpr float kd = 0.025f;          // V / (degree / second).
constexpr float deadband_deg = 2.0f;
constexpr float rate_deadband_dps = 5.0f;
constexpr float rate_filter_seconds = 0.06f;
constexpr float max_correction_volts = 2.0f;
constexpr float max_recovery_deg = 20.0f; // Beyond this, stop active correction (no guaranteed recovery).
constexpr float max_recovery_seconds = 0.6f; // Sustained tilt latches correction OFF until level.
}
