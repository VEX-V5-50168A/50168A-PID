#include "vex.h"
#include "calibration.h"
#include "calibration_math.h"

std::atomic<bool> calibration_active{false};
std::atomic<bool> calibration_driver_running{false};
std::atomic<bool> calibration_driver_paused{false};

namespace {
enum class Stage { ready, recording, result };

struct Session {
  int mode = -1;
  Stage stage = Stage::ready;
  int turns = 1;
  double actual_distance = 48;
  double gyro_start = 0;
  double left_start = 0;
  double right_start = 0;
  double tracker_start = 0;
  double gyro_delta = 0;
  double left_delta = 0;
  double right_delta = 0;
  double tracker_delta = 0;
  double seconds = 0;
  bool tracker = false;
  bool motion_ready = false;
  vex::timer elapsed;
};
Session session;

void enter_mode(int mode) {
  session.mode = mode;
  session.stage = Stage::ready;
  session.turns = 1;
  session.actual_distance = 48;
  session.motion_ready = false;
  calibration_driver_paused = false; // Require a fresh acknowledgement for this page.
  calibration_active = true;
}

bool forward_rotation_configured() {
  return chassis.drive_setup == TANK_ONE_FORWARD_ROTATION ||
         chassis.drive_setup == TANK_TWO_ROTATION ||
         chassis.drive_setup == HOLONOMIC_TWO_ROTATION;
}

void capture() {
  session.gyro_delta = chassis.Gyro.rotation(vex::deg) - session.gyro_start;
  session.left_delta = chassis.get_left_position_in() - session.left_start;
  session.right_delta = chassis.get_right_position_in() - session.right_start;
  if (session.tracker && !chassis.R_ForwardTracker.installed()) session.tracker = false;
  if (session.tracker) {
    session.tracker_delta = chassis.get_ForwardTracker_position() - session.tracker_start;
  }
  session.seconds = session.elapsed.time(vex::msec) / 1000.0;
}

void draw(bool sensor_ready) {
  using namespace vex;
  brain_ui::begin_frame();
  const char* titles[] = {"IMU scale", "Distance", "IMU drift"};
  for (int i = 0; i < 3; ++i) {
    brain_ui::button(brain_ui::tabs[i], titles[i], true, session.mode == i);
  }
  if (!sensor_ready) {
    Brain.Screen.printAt(10, 72, "IMU not ready: restart, keep still");
    Brain.Screen.printAt(10, 108, "Check the IMU cable and port");
  } else if (!session.motion_ready) {
    Brain.Screen.printAt(10, 72, "Pausing driver control...");
    Brain.Screen.printAt(10, 108, "Wait for Start before moving");
  } else if (session.mode == 0) {
    Brain.Screen.printAt(10, 64, "Full turns: %d", session.turns);
    if (session.stage == Stage::ready) {
      Brain.Screen.printAt(10, 88, "Mark start direction on floor");
      Brain.Screen.printAt(10, 112, "Tap Start; rotate by hand, one way");
      Brain.Screen.printAt(10, 136, "Align to mark, stop, then Finish");
    } else {
      Brain.Screen.printAt(10, 88, "Raw change: %.2f deg", session.gyro_delta);
      if (session.stage == Stage::recording) {
        Brain.Screen.printAt(10, 112, "Align to mark after %d full turns", session.turns);
        Brain.Screen.printAt(10, 136, "Stop moving, then tap Finish");
      } else {
        double suggestion = 0;
        if (calibration_math::gyro_scale(session.gyro_delta, session.turns,
                                         calibration_config.gyro_scale, suggestion)) {
          Brain.Screen.printAt(10, 112, "gyro_scale: %.3f -> %.3f", calibration_config.gyro_scale, suggestion);
          Brain.Screen.printAt(10, 136, "Copy result to robot-config.cpp");
        } else {
          Brain.Screen.printAt(10, 112, "Invalid: check full-turn count");
        }
      }
    }
  } else if (session.mode == 1) {
    Brain.Screen.printAt(10, 64, "Actual travel: %.1f in", session.actual_distance);
    if (session.stage == Stage::ready) {
      Brain.Screen.printAt(10, 88, "Tap Start at the tape mark");
      Brain.Screen.printAt(10, 112, "Push straight to measured end mark");
      Brain.Screen.printAt(10, 136, "Stop moving, then tap Finish");
    } else {
      Brain.Screen.printAt(10, 88, "L: %.2f  R: %.2f in", session.left_delta, session.right_delta);
      if (session.stage == Stage::recording) {
        Brain.Screen.printAt(10, 112, "Stop at end mark; tap Finish");
      } else {
        const double heading = session.gyro_delta * 360.0 / calibration_config.gyro_scale;
        double suggestion = 0;
        const double measured = (session.left_delta + session.right_delta) / 2;
        if (calibration_math::straight_distance(session.left_delta, session.right_delta, heading) &&
            calibration_math::wheel_diameter(calibration_config.drive_wheel_diameter,
                                             session.actual_distance, measured, suggestion)) {
          Brain.Screen.printAt(10, 112, "Drive diameter: %.4f in", suggestion);
          const bool tracker_valid = session.tracker && session.tracker_delta * measured > 0 &&
              calibration_math::wheel_diameter(calibration_config.forward_tracker_diameter,
                                               session.actual_distance, session.tracker_delta, suggestion);
          if (tracker_valid) {
            Brain.Screen.printAt(10, 136, "Fwd diameter: %.4f in", suggestion);
          } else {
            Brain.Screen.printAt(10, 136, session.tracker ? "Fwd invalid: check direction/contact" : "Forward rotation tracker unavailable");
          }
        } else {
          Brain.Screen.printAt(10, 112, "Invalid: push straight, at least 6 in");
          Brain.Screen.printAt(10, 136, "Check encoder signs and IMU turn");
        }
      }
    }
  } else {
    if (session.stage == Stage::ready) {
      Brain.Screen.printAt(10, 64, "Keep robot still for 10 seconds");
      Brain.Screen.printAt(10, 88, "Tap Start for drift measurement");
    } else {
      const double drift = session.gyro_delta * 360.0 / calibration_config.gyro_scale;
      Brain.Screen.printAt(10, 64, "Elapsed: %.1f / 10 s", session.seconds);
      Brain.Screen.printAt(10, 88, "Heading change: %+.3f deg", drift);
      if (session.stage == Stage::result && session.seconds > 0) {
        Brain.Screen.printAt(10, 112, "Observed drift: %+.3f deg/min", drift * 60 / session.seconds);
        Brain.Screen.printAt(10, 136, "Diagnostic only; repeat while still");
      }
    }
  }

  const bool editable = sensor_ready && session.motion_ready && session.stage != Stage::recording;
  if (session.mode == 0) {
    Brain.Screen.printAt(10, 168, "Turns (1-5)");
    brain_ui::button(brain_ui::fewer_turns, "-", editable && session.turns > 1);
    brain_ui::button(brain_ui::more_turns, "+", editable && session.turns < 5);
  } else if (session.mode == 1) {
    const char* labels[] = {"-12 in", "-0.1 in", "+0.1 in", "+12 in"};
    for (int i = 0; i < 4; ++i) {
      const bool in_range = i < 2 ? session.actual_distance > 6 : session.actual_distance < 240;
      brain_ui::button(brain_ui::distance_steps[i], labels[i], editable && in_range);
    }
  }
  const bool running = session.stage == Stage::recording;
  const bool action_enabled = sensor_ready && session.motion_ready && session.stage != Stage::result &&
                              !(session.mode == 2 && running);
  const char* label = !sensor_ready ? "No IMU" : !session.motion_ready ? "Wait..." :
      session.stage == Stage::result ? "Done" :
      !running ? "Start" : session.mode == 2 ? "Measuring..." : "Finish";
  brain_ui::button(brain_ui::menu, "Menu");
  brain_ui::button(brain_ui::reset, "Reset");
  brain_ui::button(brain_ui::action, label, action_enabled, true);
  Brain.Screen.render();
}
} // namespace

int calibration_tick(int mode, bool allowed, bool imu_ready, brain_ui::Touch touch) {
  if (!allowed || mode < 0 || mode > 2) {
    session.mode = -1;
    session.stage = Stage::ready;
    calibration_active = false;
    return -1; // Do not interfere with an enabled competition callback.
  }

  if (session.mode != mode) {
    enter_mode(mode);
    touch = {}; // Opening a page must not also start a measurement.
  }
  if (touch.hits(brain_ui::menu)) {
    session.mode = -1;
    session.stage = Stage::ready;
    calibration_active = false;
    return -1;
  }
  for (int i = 0; i < 3; ++i) {
    if (touch.hits(brain_ui::tabs[i]) && mode != i) {
      mode = i;
      enter_mode(mode);
      touch = {};
    }
  }

  const bool sensor_ready = imu_ready && chassis.Gyro.installed() && !chassis.Gyro.isCalibrating();
  if (!session.motion_ready &&
      (!calibration_driver_running.load() || calibration_driver_paused.load())) {
    // Either no driver task is active or it has finished its last command and
    // acknowledged the pause. Never drive motors from the calibration screen.
    chassis.drive_stop(vex::coast);
    float_intake.stop(vex::brake);
    dr4b_hold(); // Both DR4B motors brake so the lift stays (about) at its height.
    session.motion_ready = true;
    touch = {}; // A tap made while waiting cannot start the measurement.
  }
  if (!sensor_ready || touch.hits(brain_ui::reset)) session.stage = Stage::ready;

  // References can be edited before measurement and after the readings freeze.
  if (sensor_ready && session.motion_ready && session.stage != Stage::recording) {
    if (mode == 0) {
      if (touch.hits(brain_ui::more_turns) && session.turns < 5) ++session.turns;
      if (touch.hits(brain_ui::fewer_turns) && session.turns > 1) --session.turns;
    } else if (mode == 1) {
      const double steps[] = {-12, -0.1, 0.1, 12};
      for (int i = 0; i < 4; ++i) {
        if (touch.hits(brain_ui::distance_steps[i])) session.actual_distance += steps[i];
      }
      session.actual_distance = std::max(6.0, std::min(240.0, session.actual_distance));
    }
  }

  if (session.stage == Stage::recording) {
    capture();
    if (mode == 2 && session.seconds >= 10) session.stage = Stage::result;
  }
  if (sensor_ready && session.motion_ready && touch.hits(brain_ui::action)) {
    if (session.stage == Stage::ready) {
      session.gyro_start = chassis.Gyro.rotation(vex::deg);
      session.left_start = chassis.get_left_position_in();
      session.right_start = chassis.get_right_position_in();
      session.tracker = mode == 1 && forward_rotation_configured() && chassis.R_ForwardTracker.installed();
      session.tracker_start = session.tracker ? chassis.get_ForwardTracker_position() : 0;
      session.gyro_delta = session.left_delta = session.right_delta = session.tracker_delta = 0;
      session.seconds = 0;
      session.elapsed.reset();
      session.stage = Stage::recording;
    } else if (session.stage == Stage::recording && mode != 2) {
      capture();
      session.stage = Stage::result;
    }
  }

  draw(sensor_ready);
  return mode;
}
