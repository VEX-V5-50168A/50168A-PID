#!/usr/bin/env python3
"""Run locally: python3 tests/check_control.py. Check actual PID/odometry code without driving the robot."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="50168a-control-") as tmp:
    tmp = Path(tmp)
    # These three math files use no VEX hardware. Compile the actual project sources with a minimal header.
    (tmp / "vex.h").write_text('''#pragma once
#include <cmath>
#include <algorithm>
#include "JAR-Template/PID.h"
#include "JAR-Template/odom.h"
#include "JAR-Template/util.h"
''')
    (tmp / "check.cpp").write_text(r'''
#include "vex.h"
#include <cassert>
#include <cstdio>
#include <limits>
#include "JAR-Template/distance_feedback.h"
#include "dr4b.h"
#include "driver_throttle.h"

int main() {
  // Driver throttle: enough low-stick voltage, continuous/symmetric mapping,
  // bounded acceleration, immediate release, and safe restart after pauses.
  assert(DriverThrottle::target(5) == 0);
  assert(DriverThrottle::target(5.001f) < 0.002f);
  assert(DriverThrottle::target(15) == 18);
  assert(std::fabs(DriverThrottle::target(15.001f) - 18) < 0.002f);
  assert(DriverThrottle::target(100) == 100);
  float previous_throttle = -100;
  for (int stick = -100; stick <= 100; ++stick) {
    const float output = DriverThrottle::target(stick);
    assert(output >= previous_throttle && std::fabs(output) <= 100);
    assert(output == -DriverThrottle::target(-stick));
    previous_throttle = output;
  }
  for (int sign : {-1, 1}) {
    DriverThrottle throttle;
    throttle.reset(0);
    for (int ms = 10; ms <= 400; ms += 10) {
      assert(std::fabs(throttle.update(sign * 100, ms) - sign * ms * 0.25f) < 0.001f);
    }
    assert(throttle.update(sign * 15, 410) == sign * 18); // Slow down immediately.
    assert(throttle.update(-sign * 100, 420) == 0);       // Reverse through zero.
    assert(throttle.update(-sign * 100, 430) == -sign * 2.5f);
    assert(throttle.update(0, 440) == 0);                 // No lingering throttle.
    assert(throttle.update(sign * 100, 1440) == sign * 5); // No jump after a stall.
    throttle.reset(2000);
    assert(throttle.update(sign * 100, 2010) == sign * 2.5f);
    throttle.reset(3000);
    for (int ms = 3010; ms <= 3100; ms += 10) throttle.update(sign * 15, ms);
    assert(throttle.update(sign * 15, 3110) == sign * 18); // Small input settles.
  }
  // Check the driver response around zero, throughout the signed input range,
  // and at full stick. Curves must never reverse input or lose full output.
  for (float blend : {0.f, 0.5f, 0.7f, 1.f}) {
    assert(joystick_curve(0, blend) == 0);
    assert(joystick_curve(5, blend) == 0);
    assert(joystick_curve(-5, blend) == 0);
    assert(joystick_curve(5.01f, blend) < 0.011f); // No jump at the deadband edge.
    assert(joystick_curve(100, blend) == 100);
    assert(joystick_curve(-100, blend) == -100);
    float previous = -100;
    for (int input = -100; input <= 100; ++input) {
      const float output = joystick_curve(input, blend);
      assert(std::fabs(output) <= 100);
      assert(output >= previous);
      assert(std::fabs(output + joystick_curve(-input, blend)) < 0.001f);
      previous = output;
    }
  }
  assert(joystick_curve(20, 0.5f) < 10);
  assert(joystick_curve(50, 0.7f) < joystick_curve(50, 0.5f));

  // Combining throttle and turn must preserve direction/ratio and stay within
  // voltage bounds. Saturating each side separately would fail the 3:1 case.
  float left, right;
  arcade_voltage_mix(100, 50, left, right);
  assert(std::fabs(left - 12) < 0.001f && std::fabs(right - 4) < 0.001f);
  arcade_voltage_mix(0, -100, left, right);
  assert(left == -12 && right == 12);
  arcade_voltage_mix(0, 0, left, right);
  assert(left == 0 && right == 0);
  for (int throttle = -100; throttle <= 100; throttle += 5) {
    for (int turn = -100; turn <= 100; turn += 5) {
      arcade_voltage_mix(throttle, turn, left, right);
      assert(std::fabs(left) <= 12.001f && std::fabs(right) <= 12.001f);
      assert(std::fabs(left * (throttle - turn) - right * (throttle + turn)) < 0.01f);
    }
  }

  Odom odom;
  odom.set_physical_distances(0, 0);
  odom.set_position(0, 0, 0, 0, 0);
  odom.update_position(24, 0, 0);
  assert(std::fabs(odom.X_position) < 0.001);
  assert(std::fabs(odom.Y_position - 24) < 0.001);

  odom.set_position(0, 0, 90, 0, 0);
  odom.update_position(24, 0, 90);
  assert(std::fabs(odom.X_position - 24) < 0.001);
  assert(std::fabs(odom.Y_position) < 0.001);

  // Move forward 1 inch across heading zero: position must not jump or collapse toward zero.
  for (int direction : {-1, 1}) {
    const float start = direction > 0 ? 359 : 1;
    const float end = direction > 0 ? 1 : 359;
    odom.set_position(0, 0, start, 0, 0);
    odom.update_position(1, 0, end);
    assert(std::fabs(odom.X_position) < 0.001);
    assert(std::fabs(odom.Y_position - 1) < 0.001);
  }

  // Turn 90 degrees with a wheel offset of 2 inches: subtract its arc without reporting translation.
  odom.set_physical_distances(2, 0);
  odom.set_position(0, 0, 0, 0, 0);
  odom.update_position(-2 * to_rad(90), 0, 90);
  assert(std::hypot(odom.X_position, odom.Y_position) < 0.001);

  // Independent tracking ignores drive-wheel slip and uses relative baselines.
  DriveDistanceFeedback travel(100, 500, 0, 0, true);
  assert(std::fabs(travel.update(150, 524, 0, true) - 24) < 0.001f);
  // Losing the tracker adds only the latest encoder increment, not its slipped total.
  assert(std::fabs(travel.update(152, 0, 0, false) - 26) < 0.001f);
  assert(std::fabs(travel.update(154, 900, 0, true) - 28) < 0.001f);
  assert(!travel.using_tracker());
  DriveDistanceFeedback reverse(100, 500, 90, 0, true);
  assert(std::fabs(reverse.update(50, 476, 90, true) + 24) < 0.001f);
  for (float offset : {-2.f, 0.f, 2.f}) {
    for (int direction : {-1, 1}) {
      const float start = direction > 0 ? 359 : 1;
      const float end = direction > 0 ? 1 : 359;
      DriveDistanceFeedback turning(0, 0, start, offset, true);
      const float tracker_delta = -offset * to_rad(2.f * direction);
      assert(std::fabs(turning.update(100, tracker_delta, end, true)) < 0.001f);
    }
  }
  DriveDistanceFeedback invalid(0, 0, 0, 0, true);
  assert(invalid.update(3, std::numeric_limits<float>::quiet_NaN(), 0, true) == 3);
  assert(!invalid.using_tracker());

  PID settling(10, 1, 0, 0, 0, 1, 20, 1000);
  settling.compute(0.5);
  settling.compute(0.5);
  assert(!settling.is_settled());
  settling.compute(0.5);
  assert(settling.is_settled());
  PID timeout(100, 1, 0, 0, 0, 1, 100, 30);
  for (int i = 0; i < 4; ++i) timeout.compute(100);
  assert(timeout.is_settled()); // Timeout must exit even when the position error remains large.
  // DR4B (bar degrees): R1 raises, L1 lowers, neither/both hold; slow near both ends; stop at the top.
  const Dr4bSettings lift = {100, 60, 100, 25, 15};
  assert(dr4b_driver_speed(false, false, 40, lift) == 0);
  assert(dr4b_driver_speed(true, true, 40, lift) == 0);
  assert(dr4b_driver_speed(true, false, 40, lift) == 100);
  assert(dr4b_driver_speed(true, false, 90, lift) == 25);   // Slowing for the top.
  assert(dr4b_driver_speed(true, false, 100, lift) == 0);   // At the top: up holds.
  assert(dr4b_driver_speed(false, true, 100, lift) == -60); // Down still works from the top.
  assert(dr4b_driver_speed(false, true, 40, lift) == -60);
  assert(dr4b_driver_speed(false, true, 10, lift) == -25);  // Slowing for the bottom.
  assert(dr4b_driver_speed(false, true, 0, lift) == -25);   // Keeps going past 0 to find the stop...
  assert(dr4b_driver_speed(false, true, -10, lift) == -25);
  assert(dr4b_driver_speed(false, true, -25, lift) == 0);   // ...but at most 25 degrees past it.
  assert(dr4b_driver_speed(true, false, -10, lift) == 100); // Up still works from below 0.
  const Dr4bSettings unmeasured = {100, 60, 0, 25, 15};     // No top limit until it is measured.
  assert(dr4b_driver_speed(true, false, 5000, unmeasured) == 100);
  const Dr4bSettings slow_fast = {20, 15, 100, 25, 15};      // The slow speed never speeds the lift up.
  assert(dr4b_driver_speed(true, false, 95, slow_fast) == 20);
  assert(dr4b_driver_speed(false, true, 5, slow_fast) == -15);
  assert(dr4b_clamp_target(120, lift) == 100 && dr4b_clamp_target(-50, lift) == 0);
  assert(dr4b_clamp_target(45, lift) == 45 && dr4b_clamp_target(5000, unmeasured) == 5000);

  // Bottom stop: lowering near the bottom with the motors stopped for 150 ms.
  Dr4bBottomFinder finder;
  assert(!finder.update(true, 12, -25, 0, lift));   // Still moving down.
  assert(!finder.update(true, 2, -1, 100, lift));   // Stopped: start timing.
  assert(!finder.update(true, 2, 0.5, 200, lift));
  assert(finder.update(true, 2, 0, 250, lift));     // 150 ms on the stop.
  Dr4bBottomFinder blocked;                         // Stopped high up (e.g. on an object): not the bottom.
  assert(!blocked.update(true, 60, 0, 0, lift) && !blocked.update(true, 60, 0, 500, lift));
  Dr4bBottomFinder bumpy;                           // Moving again restarts the timer.
  bumpy.update(true, 2, 0, 0, lift);
  bumpy.update(true, 2, -10, 100, lift);
  assert(!bumpy.update(true, 2, 0, 200, lift) && bumpy.update(true, 2, 0, 350, lift));
  Dr4bBottomFinder holding;                         // Not lowering (just holding): never re-zero.
  assert(!holding.update(false, 0, 0, 0, lift) && !holding.update(false, 0, 0, 500, lift));

  // Top buzz: once on arrival (within 2 degrees), not again while wobbling, again after lowering 10+.
  Dr4bTopAlert alert;
  assert(!alert.update(50, lift));
  assert(alert.update(101, lift));
  assert(!alert.update(100, lift) && !alert.update(95, lift) && !alert.update(100.5, lift));
  assert(!alert.update(85, lift));
  assert(alert.update(100, lift));
  Dr4bTopAlert no_limit;
  assert(!no_limit.update(5000, unmeasured)); // No buzz until top_deg is measured.
  Dr4bTopAlert near_top;
  assert(near_top.update(98.5, lift)); // An automatic move that stops just short still buzzes.

  // Double-click: tap (<= 400 ms), release, press again within 400 ms.
  typedef Dr4bButtons B;
  B b;
  assert(b.update(true, false, 0, lift) == B::manual);       // First press moves by hand.
  assert(b.update(false, false, 100, lift) == B::manual);    // Short tap released.
  assert(b.update(true, false, 250, lift) == B::start_top);  // Second press: go to the top.
  assert(b.update(true, false, 270, lift) == B::automatic);  // Still holding: keep going.
  assert(b.update(false, false, 400, lift) == B::automatic); // Released: keep going.
  assert(b.update(false, true, 900, lift) == B::manual);     // Any new press cancels.
  assert(b.update(false, false, 950, lift) == B::manual);
  assert(b.update(false, true, 1100, lift) == B::start_bottom); // Short L1 tap + press: go to the bottom.
  assert(b.update(false, false, 1150, lift) == B::automatic);
  // A third quick press cancels instead of starting another double-click.
  assert(b.update(false, true, 1200, lift) == B::manual);

  B held;  // A long press by hand followed by a quick tap is not a double-click.
  held.update(true, false, 0, lift);
  held.update(false, false, 1000, lift);
  assert(held.update(true, false, 1100, lift) == B::manual);
  B slow;  // Too long between presses.
  slow.update(true, false, 0, lift);
  slow.update(false, false, 100, lift);
  assert(slow.update(true, false, 550, lift) == B::manual);
  B no_top; // Without a measured top limit, double-click R1 stays manual; L1 still works.
  no_top.update(true, false, 0, unmeasured);
  no_top.update(false, false, 100, unmeasured);
  assert(no_top.update(true, false, 200, unmeasured) == B::manual);
  no_top.update(false, false, 2000, unmeasured);
  no_top.update(false, true, 3000, unmeasured);
  no_top.update(false, false, 3100, unmeasured);
  assert(no_top.update(false, true, 3200, unmeasured) == B::start_bottom);
  // Jam guard: raising while the motors stand still for 500 ms means stop pushing.
  Dr4bJamGuard jam;
  assert(!jam.update(true, 0, 0) && !jam.update(true, 1, 480)); // Starting up or stuck: not yet.
  assert(jam.update(true, 2, 500));                              // 500 ms without moving: jammed.
  Dr4bJamGuard moving_up;
  assert(!moving_up.update(true, 0, 0) && !moving_up.update(true, 40, 300)); // Moving resets the timer.
  assert(!moving_up.update(true, 0, 700) && moving_up.update(true, 0, 1200));
  Dr4bJamGuard sliding;  // Too heavy and sliding down while R1 is held also counts.
  sliding.update(true, -10, 0);
  assert(sliding.update(true, -10, 500));
  Dr4bJamGuard released;
  released.update(true, 0, 0);
  assert(!released.update(false, 0, 600)); // Not raising: never jammed.
  std::puts("PASS: joystick curves/mixing, position, heading wrap, wheel offset, PID settling/timeout, DR4B limits/slow zones/bottom finder/top buzz/double-click/jam guard");
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=c++11", "-Wall", "-Wextra",
        "-I" + str(tmp), "-I" + str(ROOT / "include"), str(tmp / "check.cpp"),
        *[str(ROOT / "src/JAR-Template" / name) for name in ("odom.cpp", "PID.cpp", "util.cpp")],
        "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check")], check=True)
