#!/usr/bin/env python3
"""Exercise real driver inputs and the Drive distance loop with simulated VEX devices."""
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
#include <vector>
namespace vex {
enum rotationUnits { deg };
enum voltageUnits { volt };
enum directionType { fwd, reverse };
enum brakeType { brake, coast, hold };
enum controllerType { primary };
enum port { PORT19 = 18, PORT20 = 19, PORT21 = 20, PORT22 = 21 };
extern std::vector<int> constructed_motors, constructed_rotations;
struct motor {
  motor(int port = 0, bool = false) { constructed_motors.push_back(port); }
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
  int port;
  float reading = 0;
  bool connected = true;
  int reads = 0;
  rotation(int port = 0) : port(port) { constructed_rotations.push_back(port); }
  bool installed() { return connected; }
  float position(rotationUnits) { ++reads; return reading; }
};
extern int encoder_constructions;
extern unsigned encoder_pin_mask;
struct encoder {
  int pin;
  float reading = 0;
  encoder(int pin = 0) : pin(pin) {
    ++encoder_constructions;
    encoder_pin_mask |= 3u << pin; // An encoder configures both pins of its ADI pair.
  }
  float position(rotationUnits) { return reading; }
};
struct triport {
  int Port[8] = {0, 1, 2, 3, 4, 5, 6, 7};
  triport(int) {}
};
extern float controller_axes[4];
struct axis { int index; float value() { return controller_axes[index]; } };
struct controller {
  axis Axis1{0}, Axis2{1}, Axis3{2}, Axis4{3};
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
float vex::controller_axes[4] = {};
int vex::encoder_constructions = 0;
unsigned vex::encoder_pin_mask = 0;
std::vector<int> vex::constructed_motors, vex::constructed_rotations;
// Unit conversion of 1 inch per sensor degree simplifies the simulations.
Drive chassis(ZERO_TRACKER_NO_ODOM, motor_group(), motor_group(), 3,
              360.f / M_PI, 1, 360, 2, 8, 17, 20,
              4, 360.f / M_PI, 2, 5, 360.f / M_PI, 0);
int ticks = 0;

void reset(enum drive_setup mode, bool installed = true) {
  chassis = Drive(mode, motor_group(), motor_group(), 3,
                  360.f / M_PI, 1, 360, 2, 8, 17, 20,
                  4, 360.f / M_PI, 2, 5, 360.f / M_PI, 0);
  chassis.DriveL.reading = 100;
  chassis.DriveR.reading = 200;
  chassis.Gyro.reading = 0;
  chassis.Gyro.connected = true;
  chassis.Gyro.calibrating = false;
  if (chassis.R_ForwardTracker) {
    chassis.R_ForwardTracker->reading = 500;
    chassis.R_ForwardTracker->connected = installed;
    chassis.R_ForwardTracker->reads = 0;
  }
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
      chassis.R_ForwardTracker->reading += direction;
    }
  };
  if (explicit_heading) chassis.drive_distance(direction * 24, 0);
  else chassis.drive_distance(direction * 24);
  assert(ticks == 27); // 24 true inches, then 3 settling iterations.
  assert(std::fabs(chassis.DriveL.command) < .001f);
  assert(chassis.R_ForwardTracker->reads > 0);
}
int main() {
  assert(vex::constructed_motors.empty() && vex::constructed_rotations.empty());
  assert(!chassis.forward_tracker_installed());
  assert(chassis.get_ForwardTracker_position() == 0 && chassis.get_SidewaysTracker_position() == 0);
  chassis.control_holonomic(); // A tank setup must not touch placeholder motors.
  chassis.holonomic_drive_to_pose(0, 0);
  // Smart tracker modes must leave the three-wire ports available for pneumatics.
  assert(vex::encoder_constructions == 0 && vex::encoder_pin_mask == 0);
  for (auto mode : {ZERO_TRACKER_NO_ODOM, ZERO_TRACKER_ODOM,
                    TANK_ONE_FORWARD_ROTATION, TANK_ONE_SIDEWAYS_ROTATION,
                    TANK_TWO_ROTATION, HOLONOMIC_TWO_ROTATION}) {
    vex::constructed_motors.clear();
    vex::constructed_rotations.clear();
    Drive unused(mode, motor_group(), motor_group(), PORT21,
                 3.25f, .75f, 360, 2, 3, 4, 5, PORT19, 2, 0, PORT20, 2, 0);
    assert(!unused.E_ForwardTracker && !unused.E_SidewaysTracker);
    assert(vex::encoder_constructions == 0 && vex::encoder_pin_mask == 0);
    assert(vex::constructed_motors.size() == (mode == HOLONOMIC_TWO_ROTATION ? 4u : 0u));
    std::vector<int> expected_rotations;
    if (mode == TANK_ONE_FORWARD_ROTATION || mode == TANK_TWO_ROTATION || mode == HOLONOMIC_TWO_ROTATION)
      expected_rotations.push_back(PORT19);
    if (mode == TANK_ONE_SIDEWAYS_ROTATION || mode == TANK_TWO_ROTATION || mode == HOLONOMIC_TWO_ROTATION)
      expected_rotations.push_back(PORT20);
    assert(vex::constructed_rotations == expected_rotations);
  }

  // Real tracker conversion: one forward turn and one reversed sideways turn
  // each measure a 2-inch wheel circumference, on independent sensor ports.
  Drive centered(TANK_TWO_ROTATION, motor_group(), motor_group(), PORT21,
                 3.25f, .75f, 360, 2, 3, 4, 5, PORT19, 2, 0, PORT20, -2, 0);
  assert(centered.R_ForwardTracker->port == PORT19 && centered.R_SidewaysTracker->port == PORT20);
  assert(!centered.E_ForwardTracker && !centered.E_SidewaysTracker);
  Odom centered_pose;
  centered_pose.set_physical_distances(0, 0);
  centered_pose.set_position(0, 0, 0, 0, 0);
  centered.R_ForwardTracker->reading = 360;
  centered_pose.update_position(centered.get_ForwardTracker_position(), centered.get_SidewaysTracker_position(), 0);
  assert(std::fabs(centered_pose.X_position) < .001f);
  assert(std::fabs(centered_pose.Y_position - 2 * M_PI) < .001f);
  centered.R_SidewaysTracker->reading = -360;
  centered_pose.update_position(centered.get_ForwardTracker_position(), centered.get_SidewaysTracker_position(), 0);
  assert(std::fabs(centered_pose.X_position - 2 * M_PI) < .001f);
  assert(std::fabs(centered_pose.Y_position - 2 * M_PI) < .001f);
  centered_pose.update_position(centered.get_ForwardTracker_position(), centered.get_SidewaysTracker_position(), 90);
  assert(std::fabs(centered_pose.X_position - 2 * M_PI) < .001f);
  assert(std::fabs(centered_pose.Y_position - 2 * M_PI) < .001f); // Centered wheels add no turn displacement.
  // Legacy encoder modes configure only their selected A/B and/or G/H pairs,
  // and still return measurements through the configured encoder objects.
  for (auto mode : {TANK_ONE_FORWARD_ENCODER, TANK_ONE_SIDEWAYS_ENCODER,
                    TANK_TWO_ENCODER, HOLONOMIC_TWO_ENCODER}) {
    vex::constructed_rotations.clear();
    vex::encoder_constructions = 0;
    vex::encoder_pin_mask = 0;
    const bool forward = mode != TANK_ONE_SIDEWAYS_ENCODER;
    const bool sideways = mode != TANK_ONE_FORWARD_ENCODER;
    Drive legacy(mode, motor_group(), motor_group(), PORT21,
                 3.25f, .75f, 360, 2, 3, 4, 5, 1, 2, 0, 7, 2, 0);
    assert(vex::constructed_rotations.empty()); // ADI pins must not also initialize Smart Port sensors.
    assert(bool(legacy.E_ForwardTracker) == forward);
    assert(bool(legacy.E_SidewaysTracker) == sideways);
    assert(vex::encoder_constructions == int(forward) + int(sideways));
    assert(vex::encoder_pin_mask == ((forward ? 0x03u : 0u) | (sideways ? 0xc0u : 0u)));
    if (forward) {
      assert(legacy.E_ForwardTracker->pin == 0);
      legacy.E_ForwardTracker->reading = 360;
      assert(std::fabs(legacy.get_ForwardTracker_position() - 2 * M_PI) < .001f);
    }
    if (sideways) {
      assert(legacy.E_SidewaysTracker->pin == 6);
      legacy.E_SidewaysTracker->reading = -360;
      assert(std::fabs(legacy.get_SidewaysTracker_position() + 2 * M_PI) < .001f);
    }
  }

  // Exercise the real controller-to-motor path, including both Arcade overloads.
  const auto arcade = [] { chassis.control_arcade(0.f, .70f); };
  vex::controller_axes[2] = 100; arcade(); // Left stick up: both sides forward.
  assert(chassis.DriveL.command == 12 && chassis.DriveR.command == 12);
  vex::controller_axes[2] = 10; arcade(); // Small throttle must not use the softer half-gain curve.
  assert(chassis.DriveL.command > .63f && chassis.DriveL.command < .64f);
  assert(chassis.DriveL.command == chassis.DriveR.command);
  vex::controller_axes[2] = -10; arcade();
  assert(chassis.DriveL.command < -.63f && chassis.DriveL.command > -.64f);
  assert(chassis.DriveL.command == chassis.DriveR.command);
  vex::controller_axes[2] = -100; arcade();
  assert(chassis.DriveL.command == -12 && chassis.DriveR.command == -12);
  vex::controller_axes[2] = 0;
  vex::controller_axes[0] = 100; arcade(); // Right stick right: turn clockwise.
  assert(chassis.DriveL.command == 12 && chassis.DriveR.command == -12);
  vex::controller_axes[0] = -100; chassis.control_arcade();
  assert(chassis.DriveL.command == -12 && chassis.DriveR.command == 12);
  vex::controller_axes[0] = 0;
  vex::controller_axes[3] = 100; vex::controller_axes[1] = -100; arcade();
  assert(chassis.DriveL.command == 0 && chassis.DriveR.command == 0); // Other axes ignored.
  vex::controller_axes[3] = 0; vex::controller_axes[1] = 0;
  vex::controller_axes[2] = 5; vex::controller_axes[0] = -5; arcade();
  assert(chassis.DriveL.command == 0 && chassis.DriveR.command == 0); // Deadband.
  vex::controller_axes[2] = 100; vex::controller_axes[0] = 100; arcade();
  assert(chassis.DriveL.command == 12 && chassis.DriveR.command == 0); // Diagonal stays bounded.
  vex::controller_axes[2] = 0; vex::controller_axes[0] = 0; arcade();
  assert(chassis.DriveL.command == 0 && chassis.DriveR.command == 0); // Release stops.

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
    assert(!chassis.R_ForwardTracker);
  }
  for (int unavailable : {0, 1}) {
    reset(TANK_ONE_FORWARD_ROTATION, unavailable != 0);
    chassis.Gyro.calibrating = unavailable == 1;
    vex::on_sleep = [] { if (++ticks <= 24) move_encoders(1); assert(ticks < 100); };
    chassis.drive_distance(24);
    assert(ticks == 27);
    assert(chassis.R_ForwardTracker->reads == 0);
  }

  // Losing a slipped tracker keeps the completed distance. A reconnect with an
  // unrelated reading is ignored until the next move, avoiding a second jump.
  reset(TANK_ONE_FORWARD_ROTATION);
  int reads_at_disconnect = 0;
  vex::on_sleep = [&reads_at_disconnect] {
    ++ticks;
    assert(ticks < 100);
    if (ticks <= 17) move_encoders(2);
    if (ticks <= 10) chassis.R_ForwardTracker->reading += 1;
    if (ticks == 11) {
      chassis.R_ForwardTracker->connected = false;
      reads_at_disconnect = chassis.R_ForwardTracker->reads;
    }
    if (ticks == 12) {
      // At 10 tracked inches plus 2 encoder inches, 12 inches remain.
      assert(std::fabs(chassis.DriveL.command - 12) < .001f);
      chassis.R_ForwardTracker->connected = true;
      chassis.R_ForwardTracker->reading = 9000;
    }
  };
  chassis.drive_distance(24);
  assert(ticks == 20);
  assert(chassis.R_ForwardTracker->reads == reads_at_disconnect);
  assert(std::fabs(chassis.DriveL.command) < .001f);

  // A later move can select the reconnected sensor again using a fresh baseline.
  ticks = 0;
  vex::on_sleep = [] {
    ++ticks; assert(ticks < 100);
    if (ticks <= 24) { move_encoders(2); chassis.R_ForwardTracker->reading += 1; }
  };
  chassis.drive_distance(24);
  assert(ticks == 27);
  assert(chassis.R_ForwardTracker->reads > reads_at_disconnect);

  // No tracking wheels: forward travel is the mean of both drive sides, so an in-place turn
  // (equal and opposite sides) is zero translation and a straight move counts once.
  reset(ZERO_TRACKER_ODOM);
  const float zero_start = chassis.get_ForwardTracker_position();
  chassis.DriveL.reading += 7;
  chassis.DriveR.reading -= 7;
  assert(std::fabs(chassis.get_ForwardTracker_position() - zero_start) < .001f);
  move_encoders(5);
  assert(std::fabs(chassis.get_ForwardTracker_position() - zero_start - 5) < .001f);
  assert(chassis.get_SidewaysTracker_position() == 0);
  assert(!chassis.R_ForwardTracker);

  // A single sideways tracker combines its signed readings with the center
  // travel from both drive sides and uses only the sideways wheel's offset.
  vex::constructed_motors.clear();
  vex::constructed_rotations.clear();
  Drive single_sideways(motor_group(), motor_group(), PORT21,
                        360.f / M_PI, 1, 360, PORT20, -360.f / M_PI, 3);
  assert(single_sideways.drive_setup == TANK_ONE_SIDEWAYS_ROTATION);
  assert(vex::constructed_motors.empty());
  assert(vex::constructed_rotations == std::vector<int>{PORT20});
  const auto sample_single_sideways = [&single_sideways] {
    single_sideways.odom.update_position(single_sideways.get_ForwardTracker_position(),
                                        single_sideways.get_SidewaysTracker_position(),
                                        single_sideways.get_absolute_heading());
  };
  const auto expect_single_sideways = [&single_sideways](float x, float y) {
    assert(std::hypot(single_sideways.get_X_position() - x, single_sideways.get_Y_position() - y) < .001f);
  };
  single_sideways.DriveL.reading = 100;
  single_sideways.DriveR.reading = 200;
  single_sideways.R_SidewaysTracker->reading = 50;
  single_sideways.set_coordinates(0, 0, 0);
  single_sideways.DriveL.reading += 4;
  single_sideways.DriveR.reading += 8;
  sample_single_sideways();
  expect_single_sideways(0, 6);
  single_sideways.R_SidewaysTracker->reading -= 3;
  sample_single_sideways();
  expect_single_sideways(3, 6);
  single_sideways.DriveL.reading += 7;
  single_sideways.DriveR.reading -= 7;
  single_sideways.Gyro.reading = 90;
  single_sideways.R_SidewaysTracker->reading += 3 * to_rad(90);
  sample_single_sideways();
  expect_single_sideways(3, 6);
  assert(!single_sideways.R_ForwardTracker);

  // A disconnect contributes no lateral motion, even during a turn. After
  // reconnecting, the first reading is a fresh baseline.
  single_sideways.R_SidewaysTracker->connected = false;
  single_sideways.Gyro.reading = 180;
  sample_single_sideways();
  expect_single_sideways(3, 6);
  single_sideways.DriveL.reading += 5;
  single_sideways.DriveR.reading += 5;
  sample_single_sideways();
  expect_single_sideways(3, 1);
  single_sideways.R_SidewaysTracker->connected = true;
  single_sideways.R_SidewaysTracker->reading = 0;
  sample_single_sideways();
  expect_single_sideways(3, 1);
  single_sideways.R_SidewaysTracker->reading -= 2;
  sample_single_sideways();
  expect_single_sideways(1, 1);

  // In-place clockwise turning with a right-offset tracker is zero translation.
  // Keep requested travel at 10 inches; a false translation would alter output.
  reset(TANK_ONE_FORWARD_ROTATION);
  chassis.Gyro.reading = 359;
  chassis.set_drive_exit_conditions(.25, 20, 100);
  vex::on_sleep = [] {
    ++ticks; assert(ticks < 20);
    assert(std::fabs(chassis.DriveL.command - 10) < .001f);
    chassis.Gyro.reading += 5;
    chassis.R_ForwardTracker->reading -= 2 * to_rad(5);
  };
  chassis.drive_distance(10, 0);
  assert(ticks == 11); // Time out while still reporting zero forward travel.
  std::puts("PASS: two centered trackers, single sideways odom, conditional ADI encoders, split-stick Arcade, and drive_distance feedback");
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=gnu++11", "-Wall", "-Wextra",
        "-I" + str(tmp), "-I" + str(ROOT / "include"), str(tmp / "check.cpp"),
        *[str(ROOT / "src/JAR-Template" / name)
          for name in ("drive.cpp", "PID.cpp", "util.cpp", "odom.cpp")],
        "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check")], check=True)
