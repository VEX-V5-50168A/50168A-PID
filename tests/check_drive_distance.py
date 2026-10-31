#!/usr/bin/env python3
"""Exercise the real Drive distance loop with simulated VEX devices."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="50168a-distance-") as directory:
    tmp = Path(directory)
    (tmp / "vex.h").write_text(r'''
#pragma once
#include <algorithm>
#include <cmath>
#include <functional>
namespace vex {
enum rotationUnits { deg };
enum voltageUnits { volt };
enum directionType { fwd, reverse };
enum brakeType { brake, coast, hold };
enum controllerType { primary };
enum port { PORT22 = 22 };
struct motor {
  motor(int = 0, bool = false) {}
  void spin(directionType, float, voltageUnits) {}
};
struct motor_group {
  float reading = 0, command = 0;
  float position(rotationUnits) { return reading; }
  void spin(directionType, float output, voltageUnits) { command = output; }
  void stop(brakeType) { command = 0; }
};
struct inertial {
  float reading = 0;
  bool connected = true, calibrating = false;
  inertial(int = 0) {}
  bool installed() { return connected; }
  bool isCalibrating() { return calibrating; }
  float rotation() { return reading; }
  void setRotation(float value, rotationUnits) { reading = value; }
};
struct rotation {
  float reading = 0;
  bool connected = true;
  int reads = 0;
  rotation(int = 0) {}
  bool installed() { return connected; }
  float position(rotationUnits) { ++reads; return reading; }
};
struct encoder {
  encoder(int = 0) {}
  float position(rotationUnits) { return 0; }
};
struct triport {
  int Port[8] = {};
  triport(int) {}
};
struct axis { float value() { return 0; } };
struct controller {
  axis Axis1, Axis2, Axis3, Axis4;
  controller(controllerType) {}
};
extern std::function<void()> on_sleep;
struct task {
  task() {}
  task(int (*)()) {}
  void stop() {}
  static void sleep(int) { on_sleep(); }
};
}
using namespace vex;
#include "JAR-Template/odom.h"
#include "JAR-Template/PID.h"
#include "JAR-Template/util.h"
#include "JAR-Template/drive.h"
extern Drive chassis;
''')
    (tmp / "check.cpp").write_text(r'''
#include "vex.h"
#include <cassert>
#include <cstdio>
std::function<void()> vex::on_sleep;
// Unit conversion of 1 inch per sensor degree simplifies the simulations.
Drive chassis(ZERO_TRACKER_NO_ODOM, motor_group(), motor_group(), 3,
              360.f / M_PI, 1, 360, 2, 8, 17, 20,
              4, 360.f / M_PI, 2, 5, 360.f / M_PI, 0);
int ticks = 0;

void reset(enum drive_setup mode, bool installed = true) {
  chassis.drive_setup = mode;
  chassis.DriveL.reading = 100;
  chassis.DriveR.reading = 200;
  chassis.Gyro.reading = 0;
  chassis.Gyro.connected = true;
  chassis.Gyro.calibrating = false;
  chassis.R_ForwardTracker.reading = 500;
  chassis.R_ForwardTracker.connected = installed;
  chassis.R_ForwardTracker.reads = 0;
  ticks = 0;
  chassis.set_drive_constants(12, 1, 0, 0, 0);
  chassis.set_heading_constants(0, 0, 0, 0, 0);
  chassis.set_drive_exit_conditions(.25, 20, 1000);
}
void move_encoders(float amount) {
  chassis.DriveL.reading += amount;
  chassis.DriveR.reading += amount;
}
void drive_with_slip(enum drive_setup mode, int direction, bool explicit_heading) {
  reset(mode);
  vex::on_sleep = [direction] {
    ++ticks;
    assert(ticks < 100);
    if (ticks <= 24) {
      move_encoders(direction * 2); // Drive wheels report twice the actual travel.
      chassis.R_ForwardTracker.reading += direction;
    }
  };
  if (explicit_heading) chassis.drive_distance(direction * 24, 0);
  else chassis.drive_distance(direction * 24);
  assert(ticks == 27); // 24 true inches, then 3 settling iterations.
  assert(std::fabs(chassis.DriveL.command) < .001f);
  assert(chassis.R_ForwardTracker.reads > 0);
}
int main() {
  drive_with_slip(TANK_ONE_FORWARD_ROTATION, 1, false);
  drive_with_slip(TANK_TWO_ROTATION, -1, true);
  drive_with_slip(HOLONOMIC_TWO_ROTATION, 1, true);

  // Modes with no independent forward Rotation Sensor never probe placeholders.
  for (auto mode : {ZERO_TRACKER_NO_ODOM, ZERO_TRACKER_ODOM,
                    TANK_ONE_SIDEWAYS_ROTATION, TANK_ONE_FORWARD_ENCODER}) {
    reset(mode);
    vex::on_sleep = [] { if (++ticks <= 24) move_encoders(1); assert(ticks < 100); };
    chassis.drive_distance(24);
    assert(ticks == 27);
    assert(chassis.R_ForwardTracker.reads == 0);
  }
  for (int unavailable : {0, 1}) {
    reset(TANK_ONE_FORWARD_ROTATION, unavailable != 0);
    chassis.Gyro.calibrating = unavailable == 1;
    vex::on_sleep = [] { if (++ticks <= 24) move_encoders(1); assert(ticks < 100); };
    chassis.drive_distance(24);
    assert(ticks == 27);
    assert(chassis.R_ForwardTracker.reads == 0);
  }

  // Losing a slipped tracker keeps the completed distance. A reconnect with an
  // unrelated reading is ignored until the next move, avoiding a second jump.
  reset(TANK_ONE_FORWARD_ROTATION);
  int reads_at_disconnect = 0;
  vex::on_sleep = [&reads_at_disconnect] {
    ++ticks;
    assert(ticks < 100);
    if (ticks <= 17) move_encoders(2);
    if (ticks <= 10) chassis.R_ForwardTracker.reading += 1;
    if (ticks == 11) {
      chassis.R_ForwardTracker.connected = false;
      reads_at_disconnect = chassis.R_ForwardTracker.reads;
    }
    if (ticks == 12) {
      // At 10 tracked inches plus 2 encoder inches, 12 inches remain.
      assert(std::fabs(chassis.DriveL.command - 12) < .001f);
      chassis.R_ForwardTracker.connected = true;
      chassis.R_ForwardTracker.reading = 9000;
    }
  };
  chassis.drive_distance(24);
  assert(ticks == 20);
  assert(chassis.R_ForwardTracker.reads == reads_at_disconnect);
  assert(std::fabs(chassis.DriveL.command) < .001f);

  // A later move can select the reconnected sensor again using a fresh baseline.
  ticks = 0;
  vex::on_sleep = [] {
    ++ticks; assert(ticks < 100);
    if (ticks <= 24) { move_encoders(2); chassis.R_ForwardTracker.reading += 1; }
  };
  chassis.drive_distance(24);
  assert(ticks == 27);
  assert(chassis.R_ForwardTracker.reads > reads_at_disconnect);

  // In-place clockwise turning with a right-offset tracker is zero translation.
  // Keep requested travel at 10 inches; a false translation would alter output.
  reset(TANK_ONE_FORWARD_ROTATION);
  chassis.Gyro.reading = 359;
  chassis.set_drive_exit_conditions(.25, 20, 100);
  vex::on_sleep = [] {
    ++ticks; assert(ticks < 20);
    assert(std::fabs(chassis.DriveL.command - 10) < .001f);
    chassis.Gyro.reading += 5;
    chassis.R_ForwardTracker.reading -= 2 * to_rad(5);
  };
  chassis.drive_distance(10, 0);
  assert(ticks == 11); // Time out while still reporting zero forward travel.
  std::puts("PASS: real drive_distance tracker selection, slip, reverse, fallback, reconnect, turn offset");
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=c++11", "-Wall", "-Wextra",
        "-I" + str(tmp), "-I" + str(ROOT / "include"), str(tmp / "check.cpp"),
        *[str(ROOT / "src/JAR-Template" / name)
          for name in ("drive.cpp", "PID.cpp", "util.cpp", "odom.cpp")],
        "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check")], check=True)
