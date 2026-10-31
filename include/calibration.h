#pragma once
#include <atomic>
#include "brain_ui.h"

// The driver acknowledges a pause before measurements can start. No mutex is
// held by a competition callback that the competition system may terminate.
extern std::atomic<bool> calibration_active;
extern std::atomic<bool> calibration_driver_running;
extern std::atomic<bool> calibration_driver_paused;

// Keep these values in src/robot-config.cpp; both Drive and the calibration
// screens use them so the suggested replacement matches the active settings.
struct CalibrationConfig {
  float drive_wheel_diameter;
  float gyro_scale;
  float forward_tracker_diameter;
};

extern const CalibrationConfig calibration_config;

// mode: 0 = IMU scale, 1 = straight distance, 2 = stationary IMU drift.
// Call with -1 when calibration is not allowed/selected. This never powers motors.
// Touch must represent a fresh press. Returns the active mode, or -1 for Menu.
int calibration_tick(int mode, bool allowed, bool imu_ready, brain_ui::Touch touch = {});
