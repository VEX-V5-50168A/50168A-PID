#include "vex.h"
#include "anti_tip.h"
#include "anti_tip_config.h"
#include <atomic>
#include <cmath>
namespace {
std::atomic<bool> active{false};
bool reference_ready = false;
float pitch_zero = 0, roll_zero = 0;
}
bool anti_tip_ready() {
  return anti_tip_config::allow_enable && reference_ready && chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
}
void anti_tip_initialize() {
  active.store(false);
  reference_ready = false;
  if (!chassis.Gyro.installed() || chassis.Gyro.isCalibrating()) return;
  pitch_zero = chassis.Gyro.pitch(deg);
  roll_zero = chassis.Gyro.roll(deg);
  reference_ready = std::isfinite(pitch_zero) && std::isfinite(roll_zero);
}
bool anti_tip_enabled() { return active.load() && anti_tip_ready(); }
bool anti_tip_set_enabled(bool enabled) {
  if (enabled && (!anti_tip_ready() || !std::isfinite(anti_tip_tilt()) || !std::isfinite(anti_tip_rate()))) return false;
  active.store(enabled);
  return true;
}
float anti_tip_tilt() {
  return anti_tip_config::forward_tip_sign * std::remainder(
      anti_tip_config::use_roll ? chassis.Gyro.roll(deg) - roll_zero :
                                 chassis.Gyro.pitch(deg) - pitch_zero, 360.0f);
}

float anti_tip_rate() {
  return anti_tip_config::forward_tip_sign * chassis.Gyro.gyroRate(
      anti_tip_config::use_roll ? xaxis : yaxis, dps);
}
