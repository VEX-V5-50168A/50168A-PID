#include "vex.h"
#include <atomic>
#include "brain_menu.h"
#include "calibration.h"
#include "recorder.h"
#include "driver_throttle.h"
#include "anti_tip.h"
#include "anti_tip_math.h"

using namespace vex;
competition Competition;

std::atomic<int> current_auton_selection{0};
bool imu_ready = false;

namespace {
constexpr float turn_curve = 0.6f;
constexpr int intake_forward_speed_pct = 86;
constexpr int intake_l2_full_speed_pct = 100; // Same direction as R2, full speed.
constexpr int intake_down_reverse_speed_pct = 100; // Original L2 direction.

void stop_robot(brakeType drive_brake_mode) {
  chassis.drive_stop(drive_brake_mode);
  float_intake.stop(brake);
  dr4b_hold();
}

struct ControllerFeedback {
  Dr4bTopAlert top_alert;
  bool top_rumble_pending = false;
  double last_message_ms = -1000;
  double next_screen_ms = 0;
  char shown_recorder_status[24] = "";
  bool last_row_was_recorder = false;

  void update(double now_ms) {
    if (top_alert.update(dr4b_angle(), dr4b_settings)) top_rumble_pending = true;
    if (now_ms - last_message_ms < 60) return;

    if (top_rumble_pending) {
      Controller.rumble(".");
      top_rumble_pending = false;
    } else if (const char* pattern = recorder_take_rumble()) {
      Controller.rumble(pattern);
    } else {
      if (now_ms < next_screen_ms) return;


      const char* recorder_text = recorder_status();
      if (!last_row_was_recorder && strcmp(shown_recorder_status, recorder_text) != 0) {
        strncpy(shown_recorder_status, recorder_text, sizeof(shown_recorder_status) - 1);
        Controller.Screen.setCursor(2, 1);
        Controller.Screen.print("%s", shown_recorder_status);
        last_row_was_recorder = true;
      } else {
        Controller.Screen.setCursor(1, 1);
        Controller.Screen.print("Lift %4ld deg %3ldC ", lround(dr4b_angle()), lround(dr4b_temperature()));
        last_row_was_recorder = false;
      }
      Controller.Screen.setCursor(3, 1);
      Controller.Screen.print("Assist: %-12s", anti_tip_enabled() ? "ON" : "OFF");
      next_screen_ms = now_ms + 100;
    }
    last_message_ms = now_ms;
  }
};
} // namespace

void pre_auton() {
  vexcodeInit();
  dr4b_init();
  default_constants();
  chassis.DriveL.setStopping(brake);
  chassis.DriveR.setStopping(brake);

  Brain.Screen.printAt(10, 30, "Keep still, lift down: calibrating IMU");
  if (!chassis.Gyro.installed()) return;
  chassis.Gyro.calibrate();
  timer calibration_timer;
  while (chassis.Gyro.isCalibrating() && calibration_timer.time(msec) < 5000) {
    wait(10, msec);
  }
  imu_ready = chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
  if (imu_ready) {
    anti_tip_initialize();
    Controller.rumble(". .");
    wait(60, msec);
  }
}

void autonomous() {
  if (current_auton_selection.load() >= calibration_selection_start) {
    stop_robot(brake);
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(10, 30, "Calibration: use while disabled");
    Brain.Screen.render();
    return;
  }

  if (!imu_ready || !chassis.Gyro.installed() || chassis.Gyro.isCalibrating()) {
    chassis.drive_stop(brake);
    Brain.Screen.printAt(10, 30, "IMU not ready: restart and keep still");
    Brain.Screen.render();
    return;
  }
  default_constants();
  chassis.set_coordinates(0, 0, 0);

  // Run exactly one route matching the Brain menu order.
  switch (current_auton_selection.load()) {
    case 0: override_R_auton(); break;
    case 1: override_L_auton(); break;
    case 2: override_R_RED_auton(); break;
    case 3: override_L_RED_auton(); break;
    default: break;
  }

  stop_robot(hold);
}

void usercontrol() {

  bool grab_was_pressed = Controller.ButtonX.pressing();
  bool flippy_was_pressed = Controller.ButtonY.pressing();
  timer driver_timer;
  AntiTipController tip_control;
  ControllerFeedback feedback;
  bool motors_stopped_for_calibration = false;
  bool drive_brake_needs_reset = true;
  bool drive_holding = false; // Latches the neutral stop command.

  recorder_cancel();
  dr4b_hold();

  while (true) {

    calibration_driver_running = true;
    if (calibration_active.load()) {
      drive_holding = false;
      tip_control.reset();

      if (!motors_stopped_for_calibration) {
        stop_robot(coast);
        recorder_cancel();
        motors_stopped_for_calibration = true;
      }
      calibration_driver_paused = true;
      grab_was_pressed = Controller.ButtonX.pressing();
      flippy_was_pressed = Controller.ButtonY.pressing();
      drive_brake_needs_reset = true;
      wait(20, msec);
      continue;
    }

    calibration_driver_paused = false;
    motors_stopped_for_calibration = false;
    if (drive_brake_needs_reset) {
      chassis.drive_stop(brake);
      drive_holding = true;
      drive_brake_needs_reset = false;
    }

    const double loop_started_ms = driver_timer.time(msec);
    const bool counting_down = recorder_counting_down();


    const bool grab_pressed = Controller.ButtonX.pressing();
    const bool flippy_pressed = Controller.ButtonY.pressing();
    const bool extend_pressed = Controller.ButtonRight.pressing();
    const bool retract_pressed = Controller.ButtonLeft.pressing();
    if (!counting_down && grab_pressed && !grab_was_pressed) {
      Grab.set(!Grab.value());
    }
    if (!counting_down && flippy_pressed && !flippy_was_pressed) {
      Flippy.set(!Flippy.value());
    }
    grab_was_pressed = grab_pressed;
    flippy_was_pressed = flippy_pressed;

    if (!counting_down && extend_pressed != retract_pressed) {
      Rotate.set(extend_pressed);
    }


    if (!counting_down) {
      dr4b_driver(Controller.ButtonR1.pressing(), Controller.ButtonL1.pressing());
    }

    int intake_pct = 0;
    if (!counting_down) {
      if (Controller.ButtonDown.pressing()) {
        intake_pct = intake_down_reverse_speed_pct;
      }
      if (Controller.ButtonL2.pressing()) {
        intake_pct = -100;
      }
      if (Controller.ButtonR2.pressing()) {
        intake_pct = -intake_forward_speed_pct;
      }
      if (intake_pct != 0) {
        float_intake.spin(intake_pct > 0 ? forward : reverse, abs(intake_pct), pct);
      } else {
        float_intake.stop(brake);
      }
      const float forward_pct = DriverThrottle::target(Controller.Axis3.value());
      const float turn_pct = joystick_curve(Controller.Axis1.value(), turn_curve);
      float left_voltage, right_voltage;
      arcade_voltage_mix(forward_pct, turn_pct, left_voltage, right_voltage);
      if (anti_tip_enabled() && Competition.isEnabled()) {
        const float tilt = anti_tip_tilt();
        const float tilt_rate = anti_tip_rate();
        if (std::isfinite(tilt) && std::isfinite(tilt_rate)) {
          tip_control.update(left_voltage, right_voltage, tilt, tilt_rate, driver_timer.time(msec));
        } else {
          anti_tip_set_enabled(false);
          tip_control.reset();
        }
      } else {
        if (!anti_tip_ready()) anti_tip_set_enabled(false);
        tip_control.reset();
      }
      if (left_voltage == 0 && right_voltage == 0) {
        if (!drive_holding) chassis.drive_stop(brake); // No active position holding while parked.
        drive_holding = true;
      } else {
        drive_holding = false; // Driver input or IMU correction takes over immediately.
        chassis.drive_with_voltage(left_voltage, right_voltage);
      }
    } else {
      drive_holding = false;
      tip_control.reset();
    }

    const double now = driver_timer.time(msec);

    const bool pneumatic_input = grab_pressed || flippy_pressed || extend_pressed || retract_pressed;
    const bool lift_input = Controller.ButtonR1.pressing() || Controller.ButtonL1.pressing();
    const bool driver_input = abs(Controller.Axis3.value()) > 5 || abs(Controller.Axis1.value()) > 5 ||
        pneumatic_input || intake_pct != 0 || lift_input;
    const bool match_connected = Competition.isCompetitionSwitch() || Competition.isFieldControl();
    recorder_tick(!match_connected, imu_ready, driver_input, intake_pct, now);

    feedback.update(now);

    const double remaining_ms = recorder_period_ms - (driver_timer.time(msec) - loop_started_ms);
    wait(remaining_ms > 0 ? remaining_ms : 1, msec);
  }
}

int main() {
  pre_auton(); 
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  while (true) {
    const bool robot_enabled = Competition.isEnabled();
    const bool autonomous_mode = Competition.isAutonomous();
    if (!robot_enabled || autonomous_mode) {
      calibration_driver_running = false;
      calibration_driver_paused = false;
    }
    const bool match_connected = Competition.isCompetitionSwitch() || Competition.isFieldControl();
    const bool menu_allowed = brain_menu_allowed(robot_enabled, autonomous_mode, match_connected);
    const int next_selection = brain_menu_tick(
        current_auton_selection.load(), menu_allowed, imu_ready, robot_enabled);
    if (menu_allowed) current_auton_selection = next_selection;
    wait(20, msec);
  }
}
