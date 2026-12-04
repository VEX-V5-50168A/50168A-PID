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
#include "controller_ui.h"

using namespace vex;
competition Competition;

std::atomic<int> current_auton_selection{0};
// Driver control: press Y to set this spot to X 0, Y 0, heading 0. The controller then shows
// the live X/Y (bottom row) and heading (top row) for measuring auton points.
std::atomic<bool> pose_ready{false};
bool imu_ready = false;
bool anti_tip_armed = false; // Shown on the Brain menu.

namespace {
std::atomic<uint32_t> camera_session{0};
constexpr float turn_curve = 0.6f;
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

float drive_speed_pct() {
  if (!drive_sync_sensors_ok()) return NAN;
  // Front/rear blue motors: 600 RPM = 100%. Magnitudes cannot cancel when
  // turning. Missing or invalid feedback must not suppress an early catch.
  const double speeds[] = {LF.velocity(rpm), LB.velocity(rpm), RF.velocity(rpm), RB.velocity(rpm)};
  double fastest = 0;
  for (double speed : speeds) {
    if (!std::isfinite(speed)) return NAN;
    fastest = std::max(fastest, std::fabs(speed));
  }
  return static_cast<float>(fastest / 6.0);
}

void stop_robot(brakeType drive_brake_mode) {
  chassis.drive_stop(drive_brake_mode);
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
  bool arm_rumble_pending = false;
  bool close_rumble_pending = false;
  bool was_armed = false;
  controller_ui::CloseNotice close_notice;
  controller_ui::Screen shown;
  int next_row = 0;
  bool showing_target = false;
  double last_message_ms = -1000;

  void on_auto_close(double now_ms, const char* status) {
    close_notice.start(now_ms, status);
    close_rumble_pending = true;
  }

  void update(double now_ms, const TipReadout& tip, const char* drive_status,
              pin_aim::AimReadout aim = {}, bool armed = false) {
    const double lift = dr4b_angle();
    if (top_alert.update(lift, dr4b_settings)) top_rumble_pending = true;
    const bool closed = Grab.value();
    if (armed || !closed) {
      close_notice.clear();
      close_rumble_pending = false;
    }
    if (armed && !was_armed) arm_rumble_pending = true;
    if (!armed) arm_rumble_pending = false;
    was_armed = armed;
    if (now_ms - last_message_ms < 60) return;
    if (!Controller.installed()) {
      shown = {};
      showing_target = false;
      return;
    }
    const char* pattern = nullptr;
    if (tip_rumble_pending) {
      pattern = "-";
      tip_rumble_pending = false;
    } else if (close_rumble_pending) {
      pattern = "..";
      close_rumble_pending = false;
    } else if (top_rumble_pending || brake_rumble_pending || arm_rumble_pending) {
      pattern = ".";
      top_rumble_pending = brake_rumble_pending = arm_rumble_pending = false;
    } else {
      pattern = recorder_take_rumble();
    }
    if (pattern) {
      Controller.rumble(pattern);
    } else {
      const bool heading_ready = imu_ready && chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
      const controller_ui::Input input{drive_status, aim, armed, closed,
          lround(lift), lround(dr4b_temperature()), anti_tip_armed,
          tip.fired, lround(tip.pitch.value), lround(tip.roll.value), recorder_status(),
          heading_ready ? chassis.get_unwrapped_heading() : NAN, PinCamera.index() - PORT1 + 1,
          pose_ready.load() ? chassis.get_X_position() : NAN,
          pose_ready.load() ? chassis.get_Y_position() : NAN};
      const auto screen = controller_ui::render(input, close_notice.at(now_ms));
      const bool has_target = armed && aim.piece;
      if (has_target != showing_target) next_row = 1; // Send new coordinates or loss before routine rows.
      showing_target = has_target;
      for (int i = 0; i < controller_ui::row_count; ++i) {
        const int row = (next_row + i) % controller_ui::row_count;
        if (strcmp(shown.rows[row], screen.rows[row]) == 0) continue;
        Controller.Screen.setCursor(row + 1, 1);
        Controller.Screen.print("%s", screen.rows[row]);
        strcpy(shown.rows[row], screen.rows[row]);
        next_row = (row + 1) % controller_ui::row_count;
        break;
      }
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
  pose_ready = true; // Keep showing X/Y/H on the controller after auton, from the same start (0, 0).

  auton_menu::run(current_auton_selection.load());

  stop_robot(hold);
}

void usercontrol() {
  camera_session.store(0);
  bool grab_was_pressed = Controller.ButtonX.pressing();
  bool zero_was_pressed = Controller.ButtonY.pressing();
  timer driver_timer;
  DriveAssist drive_assist;
  DriveSync drive_sync;
  pin_aim::TurnGuard turn_guard;
  uint32_t last_drive_temp_ms = 0;
  pin_aim::UpButton up_button;
  bool previously_armed = false;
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
    // Y: zero the position here (stand still when you press it). Used to measure auton points.
    const bool zero_pressed = Controller.ButtonY.pressing();
    if (zero_pressed && !zero_was_pressed && !match_connected && !counting_down) {
      chassis.set_coordinates(0, 0, 0);
      pose_ready = true;
    }
    zero_was_pressed = zero_pressed;
    const bool hard_brake = !counting_down && Controller.ButtonL2.pressing();
    const bool driver_enabled = Controller.installed() && !Competition.isAutonomous() &&
                                (!match_connected || Competition.isEnabled());
    const uint32_t now_ms = timer::system();
    const bool lift_up = Controller.ButtonR1.pressing(), lift_down = Controller.ButtonL1.pressing();
    const auto up_action = up_button.update(up_down, driver_enabled && !calibrating && !counting_down &&
                                           !grab_pressed && !hard_brake && (vision_tuning::calibration_only || (!lift_up && !lift_down)), can_send, now_ms);
    bool pickup_armed = up_action == pin_aim::UpAction::aim;
    if (pickup_armed && (!previously_armed || now_ms - last_drive_temp_ms >= 250)) {
      double hottest = -1;
      for (motor* m : {&LF, &LM, &LB, &RF, &RM, &RB}) {
        if (m->installed()) hottest = std::max(hottest, m->temperature(temperatureUnits::celsius));
      }
      if (hottest >= 0) turn_guard.sample_temperature(hottest);
      last_drive_temp_ms = now_ms;
    }
    if (!pickup_armed) turn_guard.reset_budget();
    if (pickup_armed && !previously_armed) dr4b_hold(); // Cancel any previous lift shortcut.
    previously_armed = pickup_armed;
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


    const bool retract_pressed = Controller.ButtonLeft.pressing();
    const bool extend_pressed = Controller.ButtonRight.pressing();
    if (!counting_down && grab_pressed && !grab_was_pressed) {
      Grab.set(!Grab.value());
    }
    grab_was_pressed = grab_pressed;

    if (!counting_down && (extend_pressed != retract_pressed)) {
      Rotate.set(extend_pressed);
    }
    bool hard_braking = false;
    pin_aim::AimReadout aim{};
    const char* drive_status = "BRAKE REC"; // The recorder holds the brake during countdown.
    if (!counting_down) {
      // Hard brake, lift ramp and anti-tip: see include/drive_assist.h.
      const bool imu_ok = imu_ready && chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
      const float tilt = tilt_deg();
      if (imu_ok) {
        tip_readout.pitch.add(tilt_wrap180(static_cast<float>(chassis.Gyro.pitch()) - pitch_at_start));
        tip_readout.roll.add(tilt_wrap180(static_cast<float>(chassis.Gyro.roll()) - roll_at_start));
      }
      auto steer = pin_aim::steering(up_action, session, stick_turn, hard_brake);
      if (pickup_armed) turn_guard.apply(steer, now_ms);
      const DriveCommand drive = drive_assist.step(
          DriverThrottle::target(Controller.Axis3.value()), steer.turn_pct, hard_brake,
          lift_ramp_fraction(static_cast<float>(dr4b_angle()), lift_top_deg),
          anti_tip_armed && imu_ok, tilt, driver_timer.time(msec), drive_speed_pct());
      drive_still_moving = drive.still_moving;
      dr4b_driver(lift_up, lift_down, drive.assist_active ? 0 : steer.lift_pct);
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
        drive_status = hard_braking ? "BRAKE" : "BRAKE IDLE";
      } else {
        drive_holding = false; // Driver input or IMU correction takes over immediately.
        chassis.drive_with_voltage(left_voltage, right_voltage);
        drive_status = "DRIVE";
      }
      if (steer.status && !drive.assist_active) {
        if (steer.close_claw) {
          Grab.set(true);
          feedback.on_auto_close(driver_timer.time(msec), steer.status);
          pickup_armed = false;
          up_button.cancel();
          camera_session.store(0);
        } else {
          drive_status = steer.status;
          aim = steer.readout;
        }
      }
      if (drive.assist_active) {
        drive_status = "TIP ASSIST";
        camera_session.store(0);
      }
    } else {
      drive_holding = false;
      drive_assist.reset();
      drive_sync.reset();
      drive_still_moving = false;
    }

    const double now = driver_timer.time(msec);

    const bool pneumatic_input = grab_pressed || retract_pressed || extend_pressed;
    const bool lift_input = Controller.ButtonR1.pressing() || Controller.ButtonL1.pressing();
    const bool driver_input = abs(Controller.Axis3.value()) > 5 || abs(Controller.Axis1.value()) > 5 ||
        up_down || up_action == pin_aim::UpAction::aim || hard_brake || pneumatic_input || lift_input ||
        drive_still_moving; // No recording armed mid-correction, mid-fade or while still rolling to a stop.
    if (recorder_tick(!match_connected, imu_ready, driver_input, now,
                      up_action == pin_aim::UpAction::send_run)) {
      pickup_armed = false;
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
    feedback.update(driver_timer.time(msec), tip_readout, drive_status, aim, pickup_armed);

    const double remaining_ms = recorder_period_ms - (driver_timer.time(msec) - loop_started_ms);
    wait(remaining_ms > 0 ? remaining_ms : 1, msec);
  }
}

// Camera sampling has its own timer so Brain menu drawing cannot delay steering.
static int camera_loop() {
  while (true) {
    const bool field = Competition.isCompetitionSwitch() || Competition.isFieldControl();
    const bool driver = !Competition.isAutonomous() && (!field || Competition.isEnabled());
    const uint32_t session = driver && !calibration_active.load() ? camera_session.load() : 0;
    pin_aim::poll_camera(session);
    wait(session ? 5 : 10, msec);
  }
}

// ---- AUTON TEST MODE ----
// true  = when you press Run (no competition switch or field control plugged in),
//         the robot runs the auton below once, then goes into driver control.
// false = normal behavior. SET THIS TO false BEFORE A COMPETITION.
constexpr bool run_auton_on_start = true;
// Which auton to test (0 = first in the list):
// 0 Override R, 1 Override L, 2 Override R RED, 3 Override L RED,
// 4 Blue Toggle+Pin, 5 Red Toggle+Pin, 6 Blue Path Test
constexpr int test_auton_index = 7; // -1 = off. 6 = Blue Path Test, 7 = Blue Measured Test.

static void run_test_auton() {
  if (!run_auton_on_start) return;
  // Never run at a real match: there the field/switch starts autonomous itself.
  if (Competition.isCompetitionSwitch() || Competition.isFieldControl()) return;
  if (test_auton_index < 0 || test_auton_index >= auton_menu::count) return;

  current_auton_selection = test_auton_index;
  // Short countdown so you can step back from the robot.
  for (int s = 3; s > 0; --s) {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(10, 30, true, "AUTON TEST: %s", auton_menu::names[test_auton_index]);
    Brain.Screen.printAt(10, 60, "Starting in %d... stand clear", s);
    Brain.Screen.render();
    wait(1, sec);
  }
  Brain.Screen.clearScreen();
  autonomous();
  Brain.Screen.clearScreen();
  Brain.Screen.printAt(10, 30, "Auton test done -> driver control");
  Brain.Screen.render();
}

int main() {
  pre_auton();
  run_test_auton();
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  vex::task camera_task(camera_loop);

  while (true) {
    const bool robot_enabled = Competition.isEnabled();
    const bool autonomous_mode = Competition.isAutonomous();
    const bool match_connected = Competition.isCompetitionSwitch() || Competition.isFieldControl();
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
