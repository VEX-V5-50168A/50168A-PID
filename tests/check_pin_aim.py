#!/usr/bin/env python3
"""Exercise the driver button and the real Pin steering code with a fake camera."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="50168a-pin-aim-") as tmp:
    tmp = Path(tmp)
    (tmp / "vex.h").write_text(r'''
#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <vector>
namespace vex {
struct timer {
  static uint32_t now;
  static uint32_t system() { return now; }
};
struct aivision {
  static constexpr int ALL_AIOBJS = 100;
  struct object {
    int id;
    const char* className;
    int16_t centerX, score, width, height;
    bool exists;
  };
  std::vector<object> objects;
  bool online = false;
  int snapshots = 0, enables = 0;
  bool installed() { return online; }
  void modelDetection(bool on) { if (on) ++enables; }
  int takeSnapshot(int kind, int count) {
    ++snapshots;
    return kind == ALL_AIOBJS ? std::min(count, static_cast<int>(objects.size())) : 0;
  }
};
}
using namespace vex;
extern aivision PinCamera;
''')
    (tmp / "check.cpp").write_text(r'''
#include "vex.h"
#include "pin_aim.h"
#include <cassert>
#include <cstring>

aivision PinCamera;
uint32_t timer::now = 0;
using pin_aim::UpAction;

int main() {
  pin_aim::UpButton button;
  auto press = [&](bool down, uint32_t now, bool can_send) {
    return button.update(down, true, can_send, now);
  };
  assert(press(true, 0, false) == UpAction::none);
  assert(press(false, 500, false) == UpAction::none); // Held across mode entry.
  assert(press(true, 600, true) == UpAction::none); // Standalone, completed run.
  assert(press(false, 849, true) == UpAction::send_run);
  assert(press(false, 850, true) == UpAction::none);
  assert(press(true, 900, true) == UpAction::none);
  assert(press(true, 1150, true) == UpAction::aim);
  assert(press(false, 1160, true) == UpAction::none);
  assert(button.update(true, false, false, 1200) == UpAction::none); // Calibration/countdown.
  assert(press(true, 1600, false) == UpAction::none);
  assert(press(false, 1700, false) == UpAction::none);
  assert(press(true, 1750, false) == UpAction::aim); // Match, no run or active recording.
  assert(button.pressed_ms() == 1750);
  assert(press(true, 1760, true) == UpAction::aim); // Recording finished while held.
  assert(press(false, 1770, true) == UpAction::none);
  assert(press(true, 1800, true) == UpAction::none);
  assert(press(true, 1810, false) == UpAction::aim); // Field control connected mid-press.
  assert(press(false, 1820, true) == UpAction::none);

  auto capture = [](uint32_t now) { timer::now = now; pin_aim::poll_camera(true); };
  uint32_t pressed_ms = 1950;
  auto aim = [&] { return pin_aim::steering(UpAction::aim, pressed_ms, 0, false); };
  capture(2000);
  assert(!std::strcmp(aim().status, "AIM NO CAM") && aim().turn_pct == 0);
  PinCamera.online = true;
  PinCamera.objects = {{4, "Cup", 160, 99, 100, 100, true},
                       {1, "blueRing", 161, 99, 50, 50, true},
                       {2, "RedYellow Pin", 40, 99, 60, 60, true},
                       {3, "Yellow Pin", 190, 90, 20, 20, true},
                       {0, "RedBlue Pin", 162, 20, 20, 20, true}};
  capture(2050);
  assert(PinCamera.enables == 1 && aim().turn_pct > 0 && aim().turn_pct < 20);
  for (int id = 0; id < 4; ++id) {
    PinCamera.objects = {{id, "PIN", 130, 65, 30, 30, true},
                         {id, "PIN", 190, 65, 10, 10, true}};
    capture(timer::now + 50);
    assert(aim().turn_pct < 0); // Equally far from the sight line. Larger Pin wins.
  }
  PinCamera.objects[0].centerX = 0;
  PinCamera.objects.resize(1);
  capture(2300);
  assert(aim().turn_pct == -20);
  PinCamera.objects[0].centerX = 320;
  capture(2350);
  assert(aim().turn_pct == 20);
  assert(pin_aim::steering(UpAction::aim, pressed_ms, -11, false).turn_pct == -11);
  assert(pin_aim::steering(UpAction::none, pressed_ms, 0, false).turn_pct == 0);
  assert(pin_aim::steering(UpAction::aim, pressed_ms, 0, true).turn_pct == 0);
  pressed_ms = ++timer::now; // Quick release/re-press cannot reuse the last steering command.
  assert(aim().turn_pct == 0 && !std::strcmp(aim().status, "AIM WAIT"));
  timer::now += 151; // The camera task has stalled.
  assert(aim().turn_pct == 0 && !std::strcmp(aim().status, "AIM WAIT"));
  PinCamera.objects[0].centerX = 168;
  capture(2550);
  assert(aim().turn_pct == 0 && !std::strcmp(aim().status, "AIM CENTER"));
  PinCamera.objects = {{4, "Cup", 300, 99, 50, 50, true}};
  capture(2600);
  assert(aim().turn_pct == 0 && !std::strcmp(aim().status, "AIM NO PIN"));
  PinCamera.objects.clear();
  capture(2650);
  assert(aim().turn_pct == 0);
  PinCamera.online = false;
  capture(2700);
  assert(!std::strcmp(aim().status, "AIM NO CAM"));
  PinCamera.online = true;
  PinCamera.objects = {{0, "redBluePin", 240, 90, 25, 25, true}};
  capture(2750);
  assert(PinCamera.enables == 2 && aim().turn_pct > 0);
  const int reads = PinCamera.snapshots;
  capture(2751);
  timer::now += 100;
  pin_aim::poll_camera(false);
  assert(PinCamera.snapshots == reads);
}
''')
    binary = tmp / "check"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++11", "-I", str(tmp),
                    "-I", str(ROOT / "include"), str(tmp / "check.cpp"),
                    str(ROOT / "src/pin_aim.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("Pin aim controls, target selection, handoff and camera recovery passed.")
