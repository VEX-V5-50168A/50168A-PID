#include "vex.h"
#include <atomic>
#include "brain_menu.h"
#include "calibration.h"
#include "recorder.h"
#include "driver_throttle.h"
#include "anti_tip.h"
#include "drive_assist.h"
#include "drive_sync.h"
#include "pin_aim.h"

using namespace vex;
competition Competition;

std::atomic<int> current_auton_selection{0};
bool imu_ready = false;
bool anti_tip_armed = false; // Shown on the Brain menu.

namespace {
std::atomic<uint32_t> camera_session{0};
constexpr float turn_curve = 0.6f;
constexpr int intake_forward_speed_pct = 86;
constexpr int intake_l2_full_speed_pct = 100; // Same direction as R2, full speed.
constexpr int intake_down_reverse_speed_pct = 100; // Original L2 direction.
constexpr bool drive_sync_enabled = true; // Set false to compare hand driving without RPM feedback.

// Anti-tip assist (logic and tuning in include/anti_tip.h). Always on in driver
// control once the IMU calibrated; set anti_tip_on = false to remove it.
// Which IMU axis is the robot's front/back tilt depends on how the IMU is
// mounted. Check on the robot while disabled: lift the FRONT by hand and watch
// "P" (pitch) and "R" (roll) on the Brain menu. Use the one that changes
// (tip_use_pitch), and if it goes negative when the front lifts, set tip_tilt_sign = -1.
constexpr bool anti_tip_on = true;
// The IMU's front faces the right drivetrain (mounted turned 90 degrees), so the
// robot's front/back tilt is the IMU's roll, not pitch. Checked on the robot
// 2026-11-25: tipping backward (nose up) -> roll +, forward -> roll -; leaning
// right -> pitch -, left -> pitch +. So roll with sign +1 is nose-up positive.
constexpr bool tip_use_pitch = false;
constexpr float tip_tilt_sign = 1.0f;
constexpr float tip_max_baseline_deg = 5.0f; // Robot must start roughly level.
float tip_baseline_deg = 0;
float pitch_at_start = 0, roll_at_start = 0; // For the controller tilt readout.

float raw_tilt_deg() {
  return tip_tilt_sign * static_cast<float>(tip_use_pitch ? chassis.Gyro.pitch() : chassis.Gyro.roll());
}

// Nose-up positive, relative to how the robot sat at startup.
float tilt_deg() { return raw_tilt_deg() - tip_baseline_deg; }

// The middle motors use different gearing. Average the front/rear blue motors on each side.
bool drive_sync_sensors_ok() {
  return LF.installed() && LB.installed() && RF.installed() && RB.installed();
}

void stop_robot(brakeType drive_brake_mode) {
  chassis.drive_stop(drive_brake_mode);
  float_intake.stop(brake);
  dr4b_hold();
}

// Controller line 3, e.g. "ON x1 P+3 R-14": assist armed?, times the assist fired,
// largest pitch and roll change since driver control started. The count comes
// first so the 19-column screen can only ever cut angle digits. After a tip:
// big R but x0 -> assist not reacting; everything ~0 -> IMU not seeing it.
struct TipReadout {
  TiltPeak pitch, roll;
  long fired = 0;
};

struct ControllerFeedback {
  Dr4bTopAlert top_alert;
  bool top_rumble_pending = false;
  bool tip_rumble_pending = false;
  bool brake_rumble_pending = false; // Hard brake held and the robot has stopped.
  bool next_row_is_tip = false;
  double last_message_ms = -1000;
  double next_screen_ms = 0;
  const char* shown_drive_status = "";
  char shown_recorder_status[24] = "";
  bool last_row_was_recorder = false;

  void print_drive_status(const char* drive_status, pin_aim::AimReadout aim) {
    char row[32];
    if (aim.piece) {
      snprintf(row, sizeof(row), "%s %s %+d", drive_status, aim.piece, aim.x_error);
    } else {
      snprintf(row, sizeof(row), "%s %ldd %ldC", drive_status,
          lround(dr4b_angle()), lround(dr4b_temperature()));
    }
    Controller.Screen.setCursor(1, 1);
    Controller.Screen.print("%-19.19s", row);
    shown_drive_status = drive_status;
    last_row_was_recorder = false;
    next_row_is_tip = true;
  }

  void update(double now_ms, const TipReadout& tip, const char* drive_status,
              pin_aim::AimReadout aim = {}) {
    if (top_alert.update(dr4b_angle(), dr4b_settings)) top_rumble_pending = true;
    if (now_ms - last_message_ms < 60) return;

    // Report a drive state change at the next controller update, ahead of periodic text.
    if (strcmp(shown_drive_status, drive_status) != 0) {
      print_drive_status(drive_status, aim);
      next_screen_ms = now_ms + 100;
    } else if (top_rumble_pending) {
      Controller.rumble(".");
      top_rumble_pending = false;
    } else if (tip_rumble_pending) {
      Controller.rumble("-"); // The anti-tip assist just took over.
      tip_rumble_pending = false;
    } else if (brake_rumble_pending) {
      Controller.rumble("."); // Hard brake: the robot has stopped.
      brake_rumble_pending = false;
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
      } else if (next_row_is_tip) {
        char row[32];
        snprintf(row, sizeof(row), "%s x%ld P%+ld R%+ld", anti_tip_armed ? "ON" : "OFF",
            tip.fired, lround(tip.pitch.value), lround(tip.roll.value));
        Controller.Screen.setCursor(3, 1);
        Controller.Screen.print("%-19.19s", row); // Pad to clear old characters.
        last_row_was_recorder = false;
        next_row_is_tip = false;
      } else {
        print_drive_status(drive_status, aim);
      }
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
    // A robot calibrated while tilted would read a false tilt once level and
    // drive itself, so refuse a baseline that is not roughly level.
    const float baseline = raw_tilt_deg();
    anti_tip_armed = anti_tip_on && std::isfinite(baseline) && std::fabs(baseline) <= tip_max_baseline_deg;
    tip_baseline_deg = anti_tip_armed ? baseline : 0;
    pitch_at_start = static_cast<float>(chassis.Gyro.pitch());
    roll_at_start = static_cast<float>(chassis.Gyro.roll());
    Controller.rumble(". .");
    wait(60, msec);
  }
}

void autonomous() {
  camera_session.store(0);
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
  camera_session.store(0);
  bool grab_was_pressed = Controller.ButtonX.pressing();
  bool flippy_was_pressed = Controller.ButtonY.pressing();
  timer driver_timer;
  DriveAssist drive_assist;
  DriveSync drive_sync;
  pin_aim::UpButton up_button;
  bool drive_still_moving = false; // Assist/fade/ramp still driving without the stick.
  bool brake_stop_announced = false;
  const float lift_top_deg = dr4b_settings.top_deg > 0 ? static_cast<float>(dr4b_settings.top_deg) : 165.0f;
  TipReadout tip_readout;
  ControllerFeedback feedback;
  bool motors_stopped_for_calibration = false;
  bool drive_brake_needs_reset = true;
  bool drive_holding = false; // Latches the neutral stop command.

  recorder_cancel();
  dr4b_hold();

  while (true) {

    calibration_driver_running = true;
    const bool calibrating = calibration_active.load();
    const bool counting_down = recorder_counting_down();
    const bool up_down = Controller.ButtonUp.pressing();
    const bool match_connected = Competition.isCompetitionSwitch() || Competition.isFieldControl();
    const bool can_send = !match_connected && recorder_can_send();
    const bool grab_pressed = Controller.ButtonX.pressing();
    const bool hard_brake = !counting_down && Controller.ButtonLeft.pressing();
    const bool driver_enabled = Controller.installed() && !Competition.isAutonomous() &&
                                (!match_connected || Competition.isEnabled());
    const uint32_t now_ms = timer::system();
    const auto up_action = up_button.update(up_down, driver_enabled && !calibrating && !counting_down &&
                                           !grab_pressed && !hard_brake, can_send, now_ms);
    const float stick_turn = joystick_curve(Controller.Axis1.value(), turn_curve);
    uint32_t session = camera_session.load();
    if (up_action != pin_aim::UpAction::aim || stick_turn != 0) session = 0;
    else if (!session) session = now_ms ? now_ms : UINT32_MAX;
    camera_session.store(session);
    if (calibrating) {
      drive_holding = false;
      drive_assist.reset();
      drive_sync.reset();
      drive_still_moving = false;

      if (!motors_stopped_for_calibration) {
        stop_robot(coast);
        recorder_cancel();
        motors_stopped_for_calibration = true;
      }
      calibration_driver_paused = true;
      grab_was_pressed = Controller.ButtonX.pressing();
      flippy_was_pressed = Controller.ButtonY.pressing();
      drive_brake_needs_reset = true;
      brake_stop_announced = false;
      feedback.brake_rumble_pending = false;
      feedback.update(driver_timer.time(msec), tip_readout, "COAST");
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


    const bool flippy_pressed = Controller.ButtonY.pressing();
    const bool extend_pressed = Controller.ButtonRight.pressing();
    if (!counting_down && grab_pressed && !grab_was_pressed) {
      Grab.set(!Grab.value());
    }
    if (!counting_down && flippy_pressed && !flippy_was_pressed) {
      Flippy.set(!Flippy.value());
    }
    grab_was_pressed = grab_pressed;
    flippy_was_pressed = flippy_pressed;

    if (!counting_down && extend_pressed) {
      Rotate.set(true);
    }


    if (!counting_down) {
      dr4b_driver(Controller.ButtonR1.pressing(), Controller.ButtonL1.pressing());
    }

    int intake_pct = 0;
    bool hard_braking = false;
    pin_aim::AimReadout aim{};
    const char* drive_status = "BRAKE REC"; // The recorder holds the brake during countdown.
    if (!counting_down) {
      if (Controller.ButtonDown.pressing()) {
        intake_pct = intake_down_reverse_speed_pct;
      }
      if (Controller.ButtonL2.pressing()) {
        intake_pct = -intake_l2_full_speed_pct;
      }
      if (Controller.ButtonR2.pressing()) {
        intake_pct = -intake_forward_speed_pct;
      }
      if (intake_pct != 0) {
        float_intake.spin(intake_pct > 0 ? forward : reverse, abs(intake_pct), pct);
      } else {
        float_intake.stop(brake);
      }
      // Hard brake, lift ramp and anti-tip: see include/drive_assist.h.
      const bool imu_ok = imu_ready && chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
      const float tilt = tilt_deg();
      if (imu_ok) {
        tip_readout.pitch.add(tilt_wrap180(static_cast<float>(chassis.Gyro.pitch()) - pitch_at_start));
        tip_readout.roll.add(tilt_wrap180(static_cast<float>(chassis.Gyro.roll()) - roll_at_start));
      }
      const auto steer = pin_aim::steering(up_action, session, stick_turn, hard_brake);
      const DriveCommand drive = drive_assist.step(
          DriverThrottle::target(Controller.Axis3.value()), steer.turn_pct, hard_brake,
          lift_ramp_fraction(static_cast<float>(dr4b_angle()), lift_top_deg),
          anti_tip_armed && imu_ok, tilt, driver_timer.time(msec));
      drive_still_moving = drive.still_moving;
      if (drive.assist_started) {
        ++tip_readout.fired;
        feedback.tip_rumble_pending = true;
      }
      float left_voltage, right_voltage;
      arcade_voltage_mix(drive.forward_pct, drive.turn_pct, left_voltage, right_voltage);
      if (drive_sync_enabled && drive.allow_rpm_sync &&
          drive_sync.should_sync(left_voltage, right_voltage) && drive_sync_sensors_ok()) {
        const float left_rpm = static_cast<float>((LF.velocity(rpm) + LB.velocity(rpm)) * 0.5);
        const float right_rpm = static_cast<float>((RF.velocity(rpm) + RB.velocity(rpm)) * 0.5);
        drive_sync.apply(left_voltage, right_voltage, left_rpm, right_rpm, driver_timer.time(msec));
      } else {
        drive_sync.reset();
      }
      if (left_voltage == 0 && right_voltage == 0) {
        if (!drive_holding) chassis.drive_stop(brake); // No active position holding while parked.
        drive_holding = true;
        hard_braking = hard_brake;
        drive_status = hard_braking ? "BRAKE LEFT" : "BRAKE IDLE";
      } else {
        drive_holding = false; // Driver input or IMU correction takes over immediately.
        chassis.drive_with_voltage(left_voltage, right_voltage);
        drive_status = drive.assist_active ? "TIP ASSIST" : "DRIVE";
      }
      if (steer.status && !drive.assist_active) {
        drive_status = steer.status;
        aim = steer.readout;
        if (steer.close_claw) {
          Grab.set(true);
          up_button.cancel();
          camera_session.store(0);
        }
      }
      if (drive.assist_active) camera_session.store(0);
    } else {
      drive_holding = false;
      drive_assist.reset();
      drive_sync.reset();
      drive_still_moving = false;
    }

    const double now = driver_timer.time(msec);

    const bool pneumatic_input = grab_pressed || flippy_pressed || extend_pressed || hard_brake;
    const bool lift_input = Controller.ButtonR1.pressing() || Controller.ButtonL1.pressing();
    const bool driver_input = abs(Controller.Axis3.value()) > 5 || abs(Controller.Axis1.value()) > 5 ||
        up_down || up_action == pin_aim::UpAction::aim || pneumatic_input || intake_pct != 0 || lift_input ||
        drive_still_moving; // No recording armed mid-correction, mid-fade or while still rolling to a stop.
    if (recorder_tick(!match_connected, imu_ready, driver_input, intake_pct, now,
                      up_action == pin_aim::UpAction::send_run)) {
      up_button.cancel();
      camera_session.store(0);
      // The recorder braked the drive (and may have paused to save the run):
      // restart the lift ramp from 0 instead of resuming a stale speed.
      drive_assist.reset();
      drive_sync.reset();
      drive_still_moving = false;
      drive_holding = true;
      if (!hard_braking) {
        drive_status = "BRAKE REC";
        aim = {};
      }
    }

    if (!hard_braking) {
      brake_stop_announced = false;
      feedback.brake_rumble_pending = false;
    } else if (!brake_stop_announced && std::fabs(LF.velocity(rpm)) < 10 &&
               std::fabs(RF.velocity(rpm)) < 10) {
      feedback.brake_rumble_pending = true;
      brake_stop_announced = true;
    }
    feedback.update(driver_timer.time(msec), tip_readout, drive_status, aim);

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
    const bool match_connected = Competition.isCompetitionSwitch() || Competition.isFieldControl();
    const bool driver_mode = !autonomous_mode && (!match_connected || robot_enabled);
    pin_aim::poll_camera(driver_mode && !calibration_active.load() ? camera_session.load() : 0);
    if (!robot_enabled || autonomous_mode) {
      calibration_driver_running = false;
      calibration_driver_paused = false;
    }
    const bool menu_allowed = brain_menu_allowed(robot_enabled, autonomous_mode, match_connected);
    const int next_selection = brain_menu_tick(
        current_auton_selection.load(), menu_allowed, imu_ready, robot_enabled);
    if (menu_allowed) current_auton_selection = next_selection;
    wait(20, msec);
  }
}
