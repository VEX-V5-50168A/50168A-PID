#include "vex.h"
#include <atomic>
#include "brain_menu.h"
#include "calibration.h"

using namespace vex;
competition Competition;

// Entry 0 is the empty Override routine. Old season routes run only when explicitly selected.
std::atomic<int> current_auton_selection{0};
bool imu_ready = false;

void pre_auton() {
  vexcodeInit();
  dr4b_init(); // The lift must be fully down now: this position becomes 0 degrees.
  default_constants();
  chassis.DriveL.setStopping(brake);
  chassis.DriveR.setStopping(brake);

  // Calibration stabilizes angle measurements; set_heading(0) only sets zero and cannot replace it.
  Brain.Screen.printAt(10, 30, "Keep still, lift down: calibrating IMU");
  if (!chassis.Gyro.installed()) return;
  chassis.Gyro.calibrate();
  timer calibration_timer;
  while (chassis.Gyro.isCalibrating() && calibration_timer.time(msec) < 5000) {
    wait(10, msec);
  }
  imu_ready = chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
}

void autonomous() {
  // Calibration entries are bench tools, never competition routes.
  if (current_auton_selection.load() >= calibration_selection_start) {
    chassis.drive_stop(brake);
    float_intake.stop(brake);
    dr4b_hold();
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(10, 30, "Calibration: use while disabled");
    Brain.Screen.render();
    return;
  }
  // Skip PID auton without valid heading feedback. Driver control remains available.
  if (!imu_ready || !chassis.Gyro.installed() || chassis.Gyro.isCalibrating()) {
    chassis.drive_stop(brake);
    Brain.Screen.printAt(10, 30, "IMU not ready: restart and keep still");
    Brain.Screen.render();
    return;
  }
  default_constants();
  // The starting heading is 0 degrees. With odometry enabled, also set the actual starting X/Y here.
  // This project adds no-odometry handling and duplicate-task protection to set_coordinates.
  chassis.set_coordinates(0, 0, 0);

  switch (current_auton_selection.load()) {
    case 0: override_auton(); break;
    case 1: L_left_AWP(); break;
    case 2: L_right_AWP(); break;
    case 3: R_left_AWP(); break;
    case 4: R_right_AWP(); break;
    case 5: skills_auton(); break;
    case 6: red_AWP(); break;
  }
  // v1.2.0 motion functions support chaining; returning does not automatically stop the motors.
  chassis.drive_stop(hold);
  float_intake.stop(brake);
  dr4b_hold();
}

void usercontrol() {
  // 0 = linear, 1 = cubic. Larger values make small inputs gentler; full stick
  // still requests full output. Tune turning separately for precise alignment.
  // Linear throttle gives small inputs more voltage to start both sides.
  constexpr float throttle_curve = 0.00f;
  constexpr float turn_curve = 0.70f;
  // Track the previous button state: toggle once on a press, without repeating while held.
  bool last_l2 = Controller.ButtonL2.pressing();
  bool last_r2 = Controller.ButtonR2.pressing();
  bool last_up = Controller.ButtonUp.pressing();
  timer driver_timer;
  double turn_until_ms = 0;
  double next_screen_ms = 0;
  double last_controller_ms = -1000;
  Dr4bTopAlert top_alert;
  bool buzz_pending = false;
  bool resume_braking = true;
  dr4b_hold(); // Stop any auton lift move; the driver takes over from the current height.

  bool paused_here = false; // This loop already stopped its motors for the current pause.

  while (true) {
    calibration_driver_running = true;
    if (calibration_active.load()) {
      // Finish the last driver command before acknowledging the pause, so a
      // touchscreen measurement cannot start while this loop still drives.
      // Stop the motors only once per pause: the main loop may clear the shared
      // flag while the robot reports disabled, and stopping again every loop
      // would cut off the Brain lift page.
      if (!paused_here) {
        chassis.drive_stop(coast);
        float_intake.stop(brake);
        dr4b_hold(); // Brake the lift so it stays (about) at its height during calibration.
        paused_here = true;
      }
      calibration_driver_paused = true;
      last_l2 = Controller.ButtonL2.pressing();
      last_r2 = Controller.ButtonR2.pressing();
      last_up = Controller.ButtonUp.pressing();
      turn_until_ms = 0;
      resume_braking = true;
      wait(20, msec);
      continue;
    }
    calibration_driver_paused = false;
    paused_here = false;
    if (resume_braking) {
      chassis.drive_stop(brake);
      resume_braking = false;
    }
    const bool l2 = Controller.ButtonL2.pressing();
    const bool r2 = Controller.ButtonR2.pressing();
    const bool up = Controller.ButtonUp.pressing();
    if (l2 && !last_l2) Grab.set(!Grab.value());
    if (r2 && !last_r2) Rotate.set(!Rotate.value());
    last_l2 = l2;
    last_r2 = r2; 

    // Hold R1 to raise the DR4B and L1 to lower it. Release to brake at that height.
    // It stops at 0 (the power-on bottom) and at dr4b_settings.top_deg once that is set.
    // Double-click R1 to go all the way up, or L1 all the way down; any new press cancels.
    dr4b_driver(Controller.ButtonR1.pressing(), Controller.ButtonL1.pressing());

    // A intakes; B reverses. Intake directions and speeds match the old R1/L1 controls.
    if (Controller.ButtonL2.pressing()) {
      float_intake.spin(reverse, 80, pct);
    } else if (Controller.ButtonR2.pressing()) {
      float_intake.spin(forward, 100, pct);
    } else {
      float_intake.stop(brake);
    }

    const double now = driver_timer.time(msec);
    // Buzz once when the DR4B reaches dr4b_settings.top_deg, and show the lift angle
    // (used to measure top_deg). Over the radio the controller can drop messages sent
    // closer than about 50 ms apart, so send at most one every 60 ms, buzz first.
    if (top_alert.update(dr4b_angle(), dr4b_settings)) buzz_pending = true;
    if (now - last_controller_ms >= 60) {
      if (buzz_pending) {
        Controller.rumble(".");
        buzz_pending = false;
        last_controller_ms = now;
      } else if (now >= next_screen_ms) {
        Controller.Screen.setCursor(1, 1);
        // Lift motor temperature too: V5 motors cut power from about 55 C, so a weak lift may be hot.
        Controller.Screen.print("Lift %4ld deg %3ldC ", lround(dr4b_angle()), lround(dr4b_temperature()));
        next_screen_ms = now + 200;
        last_controller_ms = now;
      }
    }

    // Keep the old Up-button 0.54-second quick turn without blocking the control loop.
    // This is a timed turn, not a precise angle. Moving either drive axis takes over immediately.
    if (up && !last_up) turn_until_ms = now + 540;
    last_up = up;
    if (abs(Controller.Axis3.value()) > 5 || abs(Controller.Axis1.value()) > 5) {
      turn_until_ms = 0;
    }
    if (now < turn_until_ms) {
      chassis.drive_with_voltage(-12, 12);
    } else {
      chassis.control_arcade(throttle_curve, turn_curve); // Keep the deadband of 5, with a continuous response at its edge.
    }
    wait(20, msec);
  }
}

int main() {
  pre_auton(); // Finish calibration before registering competition callbacks to prevent motion during calibration.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);

  while (true) {
    const bool enabled = Competition.isEnabled();
    const bool autonomous = Competition.isAutonomous();
    if (!enabled || autonomous) {
      // Competition terminates the driver callback on a mode change.
      calibration_driver_running = false;
      calibration_driver_paused = false;
    }
    const bool menu_allowed = brain_menu_allowed(enabled, autonomous,
        Competition.isCompetitionSwitch() || Competition.isFieldControl());
    const int selection = brain_menu_tick(current_auton_selection.load(), menu_allowed, imu_ready, enabled);
    if (menu_allowed) current_auton_selection = selection;
    wait(20, msec);
  }
}
