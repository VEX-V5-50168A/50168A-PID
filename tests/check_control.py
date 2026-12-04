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
#include "anti_tip.h"
#include "drive_assist.h"
#include "drive_sync.h"

// First-order drive side: 50 RPM per volt, 150 ms time constant, and one-loop measurement delay.
struct SyncSimSide {
  float rpm = 0;
  float measured_rpm = 0;

  void step(float voltage, float friction) {
    measured_rpm = rpm;
    const float drive = std::copysign(std::max(0.0f, std::fabs(voltage) - friction), voltage);
    rpm += (50 * drive - rpm) * (0.010f / 0.150f);
  }
};

float run_sync_sim(bool enabled, float left_cmd, float right_cmd) {
  DriveSync sync;
  SyncSimSide left_side, right_side;
  float worst = 0;
  for (int ms = 0; ms <= 3000; ms += 10) {
    float left = left_cmd, right = right_cmd;
    if (enabled) sync.apply(left, right, left_side.measured_rpm, right_side.measured_rpm, ms);
    left_side.step(left, 1.0f);
    right_side.step(right, 0.2f);
    if (ms >= 2000) {
      const float peak = std::max(std::fabs(left_cmd), std::fabs(right_cmd));
      const float error = (left_side.rpm * right_cmd - right_side.rpm * left_cmd) / peak;
      worst = std::max(worst, std::fabs(error));
    }
  }
  return worst;
}

void check_drive_sync() {
  DriveSync sync;
  const float tolerance = 0.0001f;
  for (float direction : {-1.0f, 1.0f}) {
    for (bool left_faster : {false, true}) {
      const float left_rpm = direction * (left_faster ? 500 : 300);
      const float right_rpm = direction * (left_faster ? 300 : 500);
      for (float command : {6.0f, 12.0f}) {
        sync.reset();
        float left = 0, right = 0;
        for (int ms = 0; ms <= 600; ms += 10) {
          left = direction * command;
          right = direction * command;
          sync.apply(left, right, left_rpm, right_rpm, ms);
        }
        // At full stick the faster side still loses at most 3 V after saturation.
        const float faster = direction * (command - 3.0f);
        const float slower = direction * std::min(12.0f, command + 3.0f);
        assert(left == (left_faster ? faster : slower));
        assert(right == (left_faster ? slower : faster));
      }
    }
  }

  for (int l = -12; l <= 12; ++l) {
    for (int r = -12; r <= 12; ++r) {
      const float limit = std::min(default_drive_sync_settings.max_correction,
                                   0.5f * std::min(std::abs(l), std::abs(r)));
      for (int left_rpm = -600; left_rpm <= 600; left_rpm += 300) {
        for (int right_rpm = -600; right_rpm <= 600; right_rpm += 300) {
          sync.reset();
          for (int ms = 0; ms <= 600; ms += 20) {
            float left = l, right = r;
            sync.apply(left, right, left_rpm, right_rpm, ms);
            assert(std::fabs(left) <= 12 && std::fabs(right) <= 12);
            assert(std::fabs(left - l) <= limit + tolerance && std::fabs(right - r) <= limit + tolerance);
          }
        }
      }
    }
  }

  assert(!sync.should_sync(0.3f, 0.3f) && !sync.should_sync(6, -6) && !sync.should_sync(8, 0));
  assert(!sync.should_sync(9, 3) && sync.should_sync(8, 6));
  sync.reset();
  float left = 6, right = 6;
  sync.apply(left, right, 300, 300, 0);
  left = 9; right = 3;
  sync.apply(left, right, 300, 300, 10);
  assert(left == 9 && right == 3);
  left = 6; right = 6;
  sync.apply(left, right, 300, 300, 20); // Back to straight with identical measured speeds.
  assert(left == 6 && right == 6);
  left = 8; right = 6;
  sync.apply(left, right, 300, 300, 30);
  assert(left > 8 && right < 6); // A gentle turn still tracks the requested ratio.
  left = 7; right = 7;
  sync.apply(left, right, 300, 300, 40); // Returning from a brief active arc also gives no kick.
  assert(left == 7 && right == 7);
  left = 8; right = 6;
  sync.apply(left, right, std::numeric_limits<float>::quiet_NaN(), 300, 50);
  assert(left == 8 && right == 6);

  // Uneven breakaway with delayed RPM samples used to alternate 3/1 V and 1/3 V.
  for (float direction : {-1.0f, 1.0f}) {
    sync.reset();
    for (int ms = 0; ms <= 200; ms += 10) {
      left = direction * 2;
      right = direction * 2;
      const float sample = ms % 20 == 0 ? 0 : 45;
      sync.apply(left, right, direction * sample, direction * (45 - sample), ms);
      assert(left == direction * 2 && right == direction * 2);
    }
  }

  sync.reset();
  float previous_left = 6, previous_right = 6;
  float steady_step = 0;
  for (int ms = 0; ms <= 400; ms += 10) {
    left = 6; right = 6;
    sync.apply(left, right, ms % 20 == 0 ? 290 : 310, 300, ms);
    const float step = std::max(std::fabs(left - previous_left), std::fabs(right - previous_right));
    assert(step <= 0.06f + tolerance);
    if (ms >= 300) steady_step = std::max(steady_step, step);
    previous_left = left;
    previous_right = right;
  }
  assert(steady_step < 0.04f);
  std::printf("Alternating RPM samples: max steady voltage step %.3f V\n", steady_step);

  sync.reset();
  left = 12; right = 12;
  sync.apply(left, right, 300, 300, 0);
  sync.apply(left, right, 500, 300, 10);
  assert(left < 12 && left >= 11.88f && right == 12); // Saturation can double the trim step.
  left = -6; right = -6;
  sync.apply(left, right, -500, -300, 20);
  assert(left == -6 && right == -6); // Reversal starts at zero trim.
  sync.apply(left, right, -500, -300, 1000);
  assert(left == -6 && right == -6); // A pause also starts at zero trim.

  for (float command : {4.0f, 8.0f, 12.0f, -8.0f}) {
    const float open = run_sync_sim(false, command, command);
    assert(open > 30 && run_sync_sim(true, command, command) < 0.35f * open);
  }
  assert(run_sync_sim(true, 9, 7) < 0.6f * run_sync_sim(false, 9, 7));
  assert(run_sync_sim(true, 8, -8) == run_sync_sim(false, 8, -8));
  std::printf("Drive sync at 8 V: %.0f RPM apart open loop, %.0f RPM with sync\n",
              run_sync_sim(false, 8, 8), run_sync_sim(true, 8, 8));
}

int main() {
  check_drive_sync();

  // Driver throttle: enough low-stick voltage, continuous/symmetric mapping,
  // bounded acceleration, immediate release, and safe restart after pauses.
  assert(DriverThrottle::target(5) == 0);
  assert(DriverThrottle::target(5.001f) < 0.002f);
  assert(DriverThrottle::target(15) == 20);
  assert(std::fabs(DriverThrottle::target(15.001f) - 20) < 0.002f);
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
      assert(std::fabs(throttle.update(sign * 100, ms) - sign * ms * 0.2f) < 0.001f);
    }
    assert(throttle.update(sign * 15, 410) == sign * 20); // Slow down immediately.
    assert(throttle.update(-sign * 100, 420) == 0);       // Reverse through zero.
    assert(throttle.update(-sign * 100, 430) == -sign * 2.0f);
    assert(throttle.update(0, 440) == 0);                 // No lingering throttle.
    assert(throttle.update(sign * 100, 1440) == sign * 4); // No jump after a stall.
    throttle.reset(2000);
    assert(throttle.update(sign * 100, 2010) == sign * 2.0f);
    throttle.reset(3000);
    for (int ms = 3010; ms <= 3100; ms += 10) throttle.update(sign * 15, ms);
    assert(throttle.update(sign * 15, 3110) == sign * 20); // Small input settles.
  }
  // A fast stick-release stop can tip even with the lift down. Keep the
  // early catch available after the wheels stop, without waiting for 12 deg.
  for (int direction : {-1, 1}) {
    for (float lift : {0.f, 1.f}) {
      DriveAssist a;
      for (int t = 0; t <= 700; t += 10) a.step(direction * 100, 0, false, lift, true, 0, t, 100);
      a.step(0, 0, false, lift, true, 0, 710, 100);
      assert(!a.step(0, 0, false, lift, true, -direction * 5, 720, 0).assist_active);
      const auto caught = a.step(0, 0, false, lift, true, -direction * 6.5f, 730, 0);
      assert(caught.assist_started && caught.forward_pct * direction > 0 && caught.turn_pct == 0);
      const auto level = a.step(0, 0, false, lift, true, 0, 740, 0);
      assert(!level.assist_active && level.forward_pct == 0 && !level.still_moving);
      for (int t = 750; t <= 1000; t += 10) {
        const auto rebound = a.step(0, 0, false, lift, true, t % 30 ? 7.f : -7.f, t, 0);
        assert(!rebound.assist_active && rebound.forward_pct == 0);
      }
    }
    // A real recovery followed by full stick in the correction's direction
    // must hand back full output once level, rather than blend for 400 ms.
    DriveAssist resumed;
    for (int t = 0; t <= 300; t += 10) {
      assert(resumed.step(direction * 100, 0, false, 1, true, -direction * 12, t, 70).assist_active);
    }
    const auto ready = resumed.step(direction * 100, 0, false, 1, true, 0, 310, 70);
    assert(!ready.assist_active && ready.forward_pct == direction * 100 && ready.allow_rpm_sync);
  }
  // The low-lift early-catch exception requires fast forward/back motion,
  // lasts only briefly, and never bypasses L2 or survives a reset.
  for (float command : {20.f, 100.f}) {
    for (float speed : {20.f, 100.f, NAN}) {
      for (bool brake : {false, true}) {
        if (command == 100 && speed == 100 && !brake) continue;
        DriveAssist a;
        a.step(command, 0, false, 0, true, 0, 0, speed);
        a.step(0, 0, brake, 0, true, 5, 10, speed);
        assert(!a.step(0, 0, brake, 0, true, 6.5f, 20, 0).assist_active);
      }
    }
  }
  for (bool reset : {false, true}) {
    DriveAssist a;
    a.step(-100, 0, false, 0, true, 0, 0, 100);
    a.step(0, 0, false, 0, true, 0, 10, 100);
    if (reset) a.reset();
    const int t = reset ? 20 : 410;
    a.step(0, 0, false, 0, true, 0, t, 0);
    a.step(0, 0, false, 0, true, 5, t + 10, 0);
    assert(!a.step(0, 0, false, 0, true, 6.5f, t + 20, 0).assist_active);
  }
  // Low-speed braking rebound must not trigger a 60% predicted catch.
  for (int direction : {-1, 1}) {
    DriveAssist a;
    for (int t=0;t<=500;t+=10) a.step(direction*20,0,false,1,true,0,t,20);
    for (int t=510;t<=1500;t+=10) {
      const float rocking = direction * ((t/30)%2 ? 7.5f : -7.5f);
      const auto out = a.step(0,0,false,1,true,rocking,t,10);
      assert(!out.assist_active);
      assert(out.forward_pct * direction >= 0 && std::fabs(out.forward_pct) <= 20);
      if (t>=700) assert(out.forward_pct==0);
    }
    // An actual severe fall still overrides the brake; no blanket lockout.
    const auto fall = a.step(0,0,false,1,true,direction*18,1510,0);
    assert(fall.assist_active && fall.forward_pct*direction < 0);
  }

  // Suppress only confirmed low-speed stops, including the threshold itself.
  // A small stick with fast wheels, a large command, or unknown wheel speed
  // must retain the early catch. Exercise forward and backward motion.
  struct StopCase { float command, speed; bool suppress; };
  const StopCase stops[] = {
      {25, 25, true}, {25.1f, 20, false}, {20, 25.1f, false},
      {20, NAN, false}, {20, INFINITY, false}};
  for (int direction : {-1, 1}) {
    for (const auto& stop : stops) {
      DriveAssist a;
      for (int t = 0; t <= 500; t += 10) {
        a.step(direction * stop.command, 0, false, 1, true, 0, t, direction * stop.speed);
      }
      assert(!a.step(0, 0, false, 1, true, direction * 5, 510, direction * stop.speed).assist_active);
      const auto out = a.step(0, 0, false, 1, true, direction * 6.5f, 520, direction * stop.speed);
      assert(out.assist_active == !stop.suppress);
    }
    // L2 at low speed, then released with sticks centered: rebound must not
    // restart the wheels. New driving input must restore early protection.
    DriveAssist a;
    for (int t = 0; t <= 500; t += 10) a.step(direction * 20, 0, false, 1, true, 0, t, 20);
    const auto brake = a.step(direction * 20, 0, true, 1, true, 5, 510, 10);
    assert(brake.forward_pct == 0 && !brake.assist_active);
    for (int t = 520; t <= 1000; t += 10) {
      const auto stopped = a.step(0, 0, false, 1, true, t % 30 ? 7.5f : -7.5f, t, 0);
      assert(!stopped.assist_active && stopped.forward_pct == 0 && !stopped.still_moving);
    }
    for (int t = 1010; t <= 1200; t += 10) a.step(direction * 20, 0, false, 1, true, 0, t, 20);
    a.step(direction * 20, 0, false, 1, true, direction * 5, 1210, 20);
    assert(a.step(direction * 20, 0, false, 1, true, direction * 6.5f, 1220, 20).assist_started);
  }

  // Low-speed neutral recovery must not keep driving or retrigger on small rebound.
  for (int side : {-1, 1}) {
    DriveAssist a;
    for (int t=0; t<=100; t+=10) a.step(15, 0, false, 0, true, 0, t);
    assert(a.step(0, 0, false, 0, true, 0, 110).forward_pct == 0);
    a.step(0, 0, false, 1, true, side*12, 120);
    auto level = a.step(0, 0, false, 1, true, 0, 130);
    assert(level.forward_pct == 0 && !level.still_moving);
    for (int t=140; t<=350; t+=10) {
      const float tilt = (t/10 % 2 ? -1 : 1) * 6.0f;
      auto rebound = a.step(0, 0, false, 1, true, tilt, t);
      assert(!rebound.assist_active && rebound.forward_pct == 0);
    }
    auto real_fall = a.step(0, 0, false, 1, true, 15, 360);
    assert(real_fall.assist_active); // Do not suppress a real large tilt.
  }
  // Anti-tip, static tilt (rate 0): quiet below enter_deg, drives toward the
  // fall, keeps correcting until below exit_deg, fades out, gives up after
  // 1.2 s but re-arms if the robot then really falls.
  {
    AntiTip tip;
    float pct = 123;
    assert(!tip.update(11.9f, 0, true, 0, pct) && pct == 123);
    assert(tip.limit_after_release(100, 0) == 100);            // No fade before any assist.
    assert(tip.update(12, 0, true, 10, pct) && pct == -60);    // Nose up -> drive backward.
    assert(tip.update(16, 0, true, 20, pct) && pct == -80);
    assert(tip.update(40, 0, true, 30, pct) && pct == -100);   // Capped.
    assert(tip.update(6, 0, true, 240, pct) && pct == -60);    // Hysteresis: still correcting.
    assert(!tip.update(3.9f, 0, true, 250, pct));               // Released after 240 ms: full fade.
    assert(tip.limit_after_release(0, 250) == -60);
    assert(tip.limit_after_release(0, 450) == -30);
    assert(tip.limit_after_release(100, 550) == -60 * 0.25f + 100 * 0.75f);
    assert(tip.limit_after_release(100, 650) == 100);          // Fade done.
    assert(tip.update(-14, 0, true, 700, pct) && pct == 70);   // Nose down -> drive forward.
    assert(!tip.update(-14, 0, true, 1901, pct));              // 1.2 s without recovering: give up.
    assert(tip.limit_after_release(80, 1901) == 70);
    assert(!tip.update(-16, 0, true, 2000, pct));              // Locked out while it just sits there...
    assert(!tip.update(-14, -60, true, 2010, pct));            // ...a real fall re-arms after
    assert(tip.update(-14, -60, true, 2020, pct) && pct == 100); // two loops in a row.
    assert(!tip.update(-2, 0, true, 2100, pct));
    assert(tip.update(-12, 0, true, 2110, pct) && pct == 60);
    tip.reset();
    assert(!tip.active() && tip.limit_after_release(100, 2120) == 100);
  }
  {
    // Early catch, lift raised only: predicted tilt = tilt + rate * 0.15 s,
    // needs 5 deg of real tilt for 2 loops in a row; ignores a robot that is
    // already recovering; a 10 ms blip gets a tiny fade, not 400 ms of drive.
    AntiTip tip;
    float pct = 123;
    assert(!tip.update(4.9f, 200, true, 0, pct));        // Under 5 deg real tilt: never early.
    assert(!tip.update(6, 10, true, 10, pct));           // Slow drift: predicted 7.5.
    assert(!tip.update(8, -40, true, 20, pct));          // Recovering on its own: predicted 2.
    assert(!tip.update(6, 50, true, 30, pct));           // Falling fast: first loop only...
    assert(tip.update(6, 50, true, 40, pct) && std::fabs(pct + 67.5f) < 0.01f); // ...second takes over.
    assert(!tip.update(9, -60, true, 50, pct));          // Coming back fast: hand back early.
    assert(std::fabs(tip.limit_after_release(0, 50) - (-67.5f * 10 / 200)) < 0.01f);
    AntiTip low;
    assert(!low.update(6, 50, false, 0, pct) && !low.update(6, 50, false, 10, pct)); // Lift low / braking.
    assert(!low.update(11.9f, 300, false, 20, pct));
    assert(low.update(12, 0, false, 30, pct) && pct == -60);   // A real 12 deg tip still counts.
    AntiTip nose_down;
    assert(!nose_down.update(-6, -40, true, 0, pct));
    assert(nose_down.update(-6, -40, true, 10, pct) && std::fabs(pct - 60) < 0.01f); // Nose down -> forward.
    assert(nose_down.update(-6, std::numeric_limits<float>::quiet_NaN(), true, 20, pct) && pct == 60);
  }
  {
    // Tilt rate: zero at first, follows a steady 50 deg/s fall, restarts after gaps/bad data.
    TiltRate rate;
    assert(rate.update(1, 0) == 0);
    for (int ms = 10; ms <= 400; ms += 10) rate.update(1 + 0.5f * ms / 10, ms);
    assert(std::fabs(rate.rate() - 50) < 0.5f);
    assert(rate.update(30, 600) == 0);               // 200 ms gap: restart.
    assert(rate.update(30, 600) == 0);               // No time passed.
    assert(rate.update(std::numeric_limits<float>::quiet_NaN(), 610) == 0);
    assert(rate.update(31, 620) == 0);               // First good sample after NaN.
    rate.reset();
    assert(rate.update(5, 700) == 0);
  }
  {
    // TiltRate + AntiTip together. A one-sample 5.5 deg glitch (hit, bad
    // reading) never triggers. A steady 60 deg/s fall is caught at about 6 deg
    // with the lift raised, and only at 12 deg with the lift low.
    for (bool lift_raised : {false, true}) {
      TiltRate rate;
      AntiTip tip;
      float pct = 0;
      for (int i = 0; i <= 20; ++i) {
        const float tilt = i == 11 ? 5.5f : 0.0f;
        assert(!tip.update(tilt, rate.update(tilt, i * 10), lift_raised, i * 10, pct));
      }
      TiltRate fall_rate;
      AntiTip fall;
      float entered_at = -1;
      for (int i = 0; i <= 40 && entered_at < 0; ++i) {
        const float tilt = 0.6f * i;
        if (fall.update(tilt, fall_rate.update(tilt, i * 10), lift_raised, i * 10, pct)) entered_at = tilt;
      }
      if (lift_raised) {
        assert(entered_at >= 5 && entered_at < 7);
      } else {
        assert(entered_at >= 12 && entered_at < 13);
      }
    }
  }
  {
    // Lift ramp: acceleration stays instant at every height. With the lift
    // raised, stops take 0.6 s; reversals still slow to zero first.
    assert(lift_ramp_fraction(0, 165) == 0 && lift_ramp_fraction(40, 165) == 0);
    assert(std::fabs(lift_ramp_fraction(102.5f, 165) - 0.5f) < 0.001f);
    assert(lift_ramp_fraction(165, 165) == 1 && lift_ramp_fraction(200, 165) == 1);
    assert(lift_ramp_fraction(std::numeric_limits<float>::quiet_NaN(), 165) == 1);
    LiftRamp r;
    assert(r.update(100, 0, 0.01f) == 100);                     // Lift low: instant start...
    assert(r.update(0, 0, 0.01f) == 0);                         // ...and instant stop.
    assert(r.update(100, 1, 0.01f) == 100);                     // Lift up: no startup delay.
    assert(std::fabs(r.update(0, 1, 0.01f) - (100 - 1.0f / 0.6f)) < 0.001f); // 0.6 s to stop.
    int steps = 1;
    while (r.output() > 0 && steps < 100) { r.update(0, 1, 0.01f); ++steps; }
    assert(steps >= 59 && steps <= 61 && r.output() == 0);
    r.reset(50);
    r.update(-100, 1, 0.01f);
    assert(r.output() > 0 && r.output() < 50);                  // Reversing: slow down first...
    for (int i = 0; i < 40; ++i) r.update(-100, 1, 0.01f);
    assert(r.output() == -100);                               // ...then accelerate immediately.
    r.reset(100);
    assert(std::fabs(r.update(0, 1, 1.0f) - (100 - 2.0f / 0.6f)) < 0.001f); // Long pause capped.
    r.reset(0);
    assert(r.update(-100, 0.5f, 0.01f) == -100);               // No acceleration delay at half lift.
    r.reset(0);
    assert(r.update(100, 1, 0) == 100);                        // Requested startup is immediate...
    r.reset(0);
    assert(r.update(100, 0, 0) == 100);                        // ...at any lift height.
  }
  {
    // After giving up at a steady 12 deg (resting on something), a one-loop
    // jolt must not re-arm it with the lift low; a real further fall does.
    TiltRate rate;
    AntiTip tip;
    float pct = 0;
    double t = 0;
    for (; t <= 1300; t += 10) tip.update(12, rate.update(12, t), false, t, pct);
    assert(!tip.active());
    assert(!tip.update(13.3f, rate.update(13.3f, t), false, t, pct));
    t += 10;
    for (int i = 0; i < 20; ++i, t += 10) assert(!tip.update(12, rate.update(12, t), false, t, pct));
    assert(!tip.update(17.5f, rate.update(17.5f, t), false, t, pct));
    t += 10;
    assert(tip.update(18, rate.update(18, t), false, t, pct));
  }
  {
    // Two-loop jolt after giving up (13.5, 14 deg: real tilt still under 12 + 5).
    // Lift low: the predicted tilt must not re-arm it. Lift raised: it does.
    for (bool lift_raised : {false, true}) {
      TiltRate rate;
      AntiTip tip;
      float pct = 0;
      double t = 0;
      for (; t <= 1300; t += 10) tip.update(12, rate.update(12, t), lift_raised, t, pct);
      assert(!tip.active());
      assert(!tip.update(13.5f, rate.update(13.5f, t), lift_raised, t, pct));
      t += 10;
      assert(tip.update(14, rate.update(14, t), lift_raised, t, pct) == lift_raised);
    }
  }
  {
    // DriveAssist: the hand-offs between hard brake, lift ramp, anti-tip and fade.
    // 1. Startup and same-direction acceleration follow the stick immediately.
    DriveAssist a;
    assert(a.step(20, 0, false, 1, true, 0, 0).forward_pct == 20);
    assert(a.step(100, 0, false, 1, true, 0, 10).forward_pct == 100);
    a.reset();
    assert(a.step(100, 0, false, 0, true, 0, 0).forward_pct == 100);   // Lift low: instant.
  }
  {
    // 2. Lift raised, driver holding full reverse, nose-down tip corrected at
    // +70%: after hand-back the drive comes down steadily and is reversing
    // within 450 ms (the fade must not feed itself and hold ~0.7 s).
    DriveAssist a;
    double t = 0;
    for (; t <= 300; t += 10) assert(a.step(-100, 0, false, 1, true, -14, t).forward_pct == 70);
    double handed_back = -1;
    float last = 1000;
    for (int i = 1; handed_back < 0 || t <= handed_back + 450; ++i, t += 10) {
      const float tilt = i <= 10 ? -14 + 1.4f * i : 0.0f; // Recovers to level over 100 ms.
      const DriveCommand c = a.step(-100, 0, false, 1, true, tilt, t);
      assert(c.forward_pct >= 0 || handed_back >= 0);    // Never pushes the other way while active.
      if (handed_back < 0 && !c.assist_active) handed_back = t;
      if (handed_back >= 0) {
        assert(!c.assist_active && c.forward_pct <= last);
        last = c.forward_pct;
      }
      assert(i < 200);
    }
    assert(last < 0);
  }
  {
    // 2b. A glitch that flips the tilt to the other side while correcting
    // hands back instead of reversing the correction.
    AntiTip tip;
    float pct = 0;
    assert(tip.update(-14, 0, true, 0, pct) && pct == 70);
    assert(!tip.update(3, 500, true, 10, pct));            // Other side, huge rate: hand back.
  }
  {
    // 3. Hard brake during the fade cancels it: letting go of L2 with the
    // stick centered must not resume the old correction.
    DriveAssist a;
    double t = 0;
    for (; t <= 300; t += 10) a.step(0, 0, false, 0, true, -12, t);
    const DriveCommand h = a.step(0, 0, false, 0, true, 0, t);
    assert(h.forward_pct == 0 && !h.still_moving); // Neutral and level: no residual assist output.
    {
      DriveAssist f = a;                             // Same fade without the brake: "moving" until it ends.
      for (double u = t + 10; u <= t + 400; u += 10) {
        const DriveCommand c = f.step(0, 0, false, 0, true, 0, u);
        assert(c.still_moving == (c.forward_pct != 0));
      }
    }
    for (t += 10; t <= 410; t += 10) assert(a.step(0, 0, true, 0, true, 0, t).forward_pct == 0);
    const DriveCommand c = a.step(0, 0, false, 0, true, 0, t);
    assert(c.forward_pct == 0 && !c.still_moving);
  }
  {
    // Sync is available during manual driving, with brake and tip recovery taking priority.
    DriveAssist a;
    assert(a.step(60, 15, false, 0, true, 0, 0).allow_rpm_sync);
    const DriveCommand brake = a.step(60, 15, true, 0, true, 0, 10);
    assert(!brake.allow_rpm_sync && brake.forward_pct == 0 && brake.turn_pct == 0);
    double t = 20;
    for (; t <= 320; t += 10) {
      const DriveCommand tip = a.step(60, 15, true, 0, true, -14, t);
      assert(tip.assist_active && !tip.allow_rpm_sync && tip.forward_pct > 60 && tip.turn_pct == 0);
    }
    const DriveCommand fade = a.step(60, 15, false, 0, true, 0, t);
    assert(!fade.assist_active && !fade.allow_rpm_sync && fade.forward_pct > 60);
    const DriveCommand resumed = a.step(60, 15, false, 0, true, 0, t + anti_tip::release_ramp_ms);
    assert(resumed.allow_rpm_sync && resumed.forward_pct == 60 && resumed.turn_pct == 15);
  }
  {
    // 4. Hard brake (or lift low) turns the early catch off: a fast pitch to
    // 7.8 deg starts the assist only without the brake, and the brake output
    // stays 0/0.
    for (bool braking : {false, true}) {
      DriveAssist a;
      bool started = false;
      for (int i = 0; i <= 13; ++i) {
        const DriveCommand c = a.step(50, 30, braking, 1, true, 0.6f * i, i * 10);
        started = started || c.assist_started;
        if (braking) assert(c.forward_pct == 0 && c.turn_pct == 0);
      }
      assert(started == !braking);
    }
  }
  {
    // 5. Lift raised: releasing the stick rolls down gently (still moving, so
    // no recording can be armed) and ends at 0. No IMU: no assist, ramp still works.
    DriveAssist a;
    double t = 0;
    for (; t <= 600; t += 10) a.step(100, 0, false, 1, true, 0, t);
    DriveCommand c = a.step(0, 0, false, 1, true, 0, t);
    assert(c.forward_pct > 90 && c.still_moving && !c.allow_rpm_sync);
    for (int i = 0, n = 0; i < 70; ++i, ++n) c = a.step(0, 0, false, 1, true, 0, t += 10);
    assert(c.forward_pct == 0 && !c.still_moving);
    DriveAssist no_imu;
    no_imu.step(0, 0, false, 1, false, 30, 0);
    assert(no_imu.step(100, 0, false, 1, false, 30, 10).forward_pct == 100 &&
           !no_imu.step(100, 0, false, 1, false, 30, 20).assist_active);
  }
  {
    // 6. Ramp re-anchoring and reset with the lift raised. a) Releasing the hard
    // brake follows the current stick, not a stale pre-brake speed.
    // b) After a pause (reset), neutral stays zero and new input is immediate. c) After a long
    // correction, neutral/level stops immediately; held input keeps its fade.
    DriveAssist a;
    double t = 0;
    for (int i = 0; i < 60; ++i, t += 10) a.step(100, 0, false, 1, true, 0, t);
    for (int i = 0; i < 5; ++i, t += 10) assert(a.step(100, 0, true, 1, true, 0, t).forward_pct == 0);
    assert(a.step(20, 0, false, 1, true, 0, t).forward_pct == 20);
    for (int i = 0; i < 60; ++i) a.step(100, 0, false, 1, true, 0, t += 10);
    a.reset();
    assert(a.step(0, 0, false, 1, true, 0, t += 2000).forward_pct == 0);
    assert(a.step(100, 0, false, 1, true, 0, t += 10).forward_pct == 100);
    for (float stick : {0.f, 20.f}) {
      DriveAssist b;
      for (t = 0; t <= 300; t += 10) assert(b.step(stick, 0, false, 1, true, -14, t).forward_pct == 70);
      const auto level = b.step(stick, 0, false, 1, true, 0, t);
      assert(!level.assist_active);
      if (stick == 0) assert(level.forward_pct == 0 && !level.still_moving);
      float f = 0;
      for (int i = 0; i < 20; ++i) f = b.step(stick, 0, false, 1, true, 0, t += 10).forward_pct;
      if (stick == 0) assert(f == 0);
      else assert(f > 70 * 0.5f + 10);
    }
  }
  {
    // 7. A very short early catch with the lift raised: after hand-back the
    // drive only shrinks from the small, scaled fade start and is 0 within 0.4 s.
    DriveAssist a;
    const float tilts[] = {0, 2, 4, 6, 6.5f, 4, 2, 0};
    double t = 0;
    bool fired = false, handed = false;
    float start = 0;
    for (int i = 0; i < 60; ++i, t += 10) {
      const DriveCommand c = a.step(0, 0, false, 1, true, i < 8 ? tilts[i] : 0.0f, t);
      fired = fired || c.assist_active;
      if (fired && !c.assist_active && !handed) {
        handed = true;
        start = c.forward_pct;
        assert(std::fabs(start) < 10);
      } else if (handed) {
        assert(std::fabs(c.forward_pct) <= std::fabs(start) + 0.01f);
        if (i >= 50) assert(c.forward_pct == 0);
      }
    }
    assert(fired && handed);
  }
  {
    // 8. A give-up survives an IMU blip and a pause: a robot resting tilted is
    // not pushed again for another 1.2 s.
    DriveAssist a;
    double t = 0;
    for (; t <= 1300; t += 10) a.step(0, 0, false, 0, true, 12, t);
    assert(!a.step(0, 0, false, 0, false, 12, t).assist_active);
    t += 10;
    for (int i = 0; i < 10; ++i, t += 10) assert(!a.step(0, 0, false, 0, true, 12, t).assist_started);
    a.reset();
    for (int i = 0; i < 10; ++i, t += 10) assert(!a.step(0, 0, false, 0, true, 12, t).assist_started);
  }
  {
    // Controller readout helpers: roll wraps at +/-180; the peak keeps its sign.
    assert(std::fabs(tilt_wrap180(179 - (-179)) - (-2)) < 0.001f);
    assert(std::fabs(tilt_wrap180(-170 - 170) - 20) < 0.001f);
    TiltPeak peak;
    for (float d : {2.f, -5.f, 4.f, std::numeric_limits<float>::quiet_NaN()}) peak.add(d);
    assert(peak.value == -5);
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
  // DR4B (bar degrees): manual R1 can pass the configured top at slow speed. Automatic and bench moves stop there.
  const Dr4bSettings lift = {100, 60, 100, 25, 15};
  assert(dr4b_driver_speed(false, false, 40, lift) == 0);
  assert(dr4b_driver_speed(true, true, 40, lift) == 0);
  assert(dr4b_driver_speed(true, false, 40, lift) == 100);
  assert(dr4b_driver_speed(true, false, 90, lift) == 25);   // Slowing for the top.
  assert(dr4b_driver_speed(true, false, 100, lift) == 0);   // At the top: up holds.
  assert(dr4b_driver_speed(true, false, 100, lift, false) == 25);
  assert(dr4b_driver_speed(true, false, 120, lift, false) == 25);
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
  std::puts("PASS: drive sync, anti-tip assist, drive assist hand-offs, lift ramp, hard brake, joystick curves/mixing, position, heading wrap, wheel offset, PID settling/timeout, DR4B limits/slow zones/bottom finder/top buzz/double-click/jam guard");
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=c++11", "-Wall", "-Wextra",
        "-I" + str(tmp), "-I" + str(ROOT / "include"), str(tmp / "check.cpp"),
        *[str(ROOT / "src/JAR-Template" / name) for name in ("odom.cpp", "PID.cpp", "util.cpp")],
        "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check")], check=True)
