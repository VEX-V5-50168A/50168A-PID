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
    int16_t centerX, centerY, width, height, score;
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


using Object = aivision::object;
Object pin(int x, int y, int w, int h, int id = 0, int score = 90) {
  return {id, "RedBlue Pin", (int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, (int16_t)score, true};
}
Object cup(int x, int y, int w, int h, int score = 90) {
  return {4, "Cup", (int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, (int16_t)score, true};
}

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

  uint32_t pressed_ms = 1950;
  timer::now = pressed_ms;
  auto aim = [&] { return pin_aim::steering(UpAction::aim, pressed_ms, 0, false); };
  auto capture = [&] { timer::now += 50; pin_aim::poll_camera(true); };
  auto expect_idle = [&](const char* status) {
    const auto result = aim();
    assert(result.turn_pct == 0 && !std::strcmp(result.status, status) && !result.offset.visible);
  };
  auto expect_grip = [&](const char* status, int x, int y, int tolerance = 0) {
    const auto result = aim();
    assert(!std::strcmp(result.status, status) && result.offset.visible);
    assert(std::abs(result.offset.x - x) <= tolerance && std::abs(result.offset.y - y) <= tolerance);
  };

  capture();
  expect_idle("AIM NO CAM");
  PinCamera.online = true;
  auto wrong_model = pin(160, 120, 25, 30, 1);
  wrong_model.className = "blueRing";
  auto weak_pin = pin(162, 120, 20, 20, 0, 20);
  PinCamera.objects = {cup(25, 170, 30, 60), wrong_model, weak_pin,
                       pin(65, 65, 14, 50), pin(190, 125, 20, 60)};
  capture();
  expect_idle("AIM WAIT");
  capture();
  assert(PinCamera.enables == 1 && aim().turn_pct > 0 && aim().turn_pct < 20);
  expect_grip("PIN RIGHT", 30, 5);

  for (int id = 0; id < 4; ++id) {
    auto left = pin(130, 115, 30, 55, id, 65);
    left.className = "PIN";
    PinCamera.objects = {left, pin(190, 110, 10, 40, id, 65)};
    capture();
    capture();
    expect_grip("PIN LEFT", -30, -5); // Equally far from the sight. Larger Pin wins.
  }
  PinCamera.objects = {pin(0, 120, 25, 30)};
  capture();
  capture();
  assert(aim().turn_pct == -20);
  PinCamera.objects[0].centerX = 320;
  capture();
  capture();
  assert(aim().turn_pct == 20);

  // For a horizontal assembly the Pin center is on the right of the sight
  // but the lip is on the left. Aiming at either object's center would miss.
  const Object horiz_pin = pin(174, 100, 70, 20);
  const Object horiz_cup = cup(108, 100, 80, 40);
  PinCamera.objects = {horiz_pin};
  capture();
  capture();
  expect_grip("PIN RIGHT", 14, -20);
  PinCamera.objects = {horiz_cup, horiz_pin};
  capture();
  expect_idle("AIM WAIT"); // One possible pair cannot immediately switch the grip.
  capture();
  expect_grip("C+P LEFT", -12, -20);
  assert(aim().turn_pct < 0);
  PinCamera.objects = {horiz_pin};
  capture();
  expect_idle("AIM WAIT"); // One missed Cup cannot steer at the Pin center.
  PinCamera.objects = {horiz_pin, horiz_cup};
  capture();
  expect_idle("AIM WAIT");
  capture();
  expect_grip("C+P LEFT", -12, -20);

  PinCamera.objects = {cup(185, 100, 80, 40), pin(120, 100, 70, 20)};
  capture();
  capture();
  expect_grip("C+P LEFT", -15, -20); // Other end of the Cup, x = 145.

  const auto standing_pin = pin(160, 82, 20, 70);
  const auto standing_cup = cup(160, 140, 40, 80);
  PinCamera.objects = {standing_pin};
  capture();
  capture();
  expect_grip("PIN X OK", 0, -38);
  PinCamera.objects = {standing_cup, standing_pin};
  capture();
  capture();
  expect_grip("C+P X OK", 0, -20); // Upper lip at y = 100, neither box center.
  assert(aim().turn_pct == 0);
  PinCamera.objects = {standing_cup, pin(160, 80, 20, 40)};
  capture();
  capture();
  expect_grip("C+P X OK", 0, -20); // Half the Pin is visible right up to the opaque lip.
  PinCamera.objects = {standing_cup, pin(160, 198, 20, 70)};
  capture();
  capture();
  expect_grip("C+P X OK", 0, 60); // Lower lip at y = 180.
  PinCamera.objects = {cup(130, 150, 85, 85), pin(174, 106, 64, 64)};
  capture();
  capture();
  expect_grip("C+P X OK", -2, 2, 1); // 45-degree assembly: lip is inside the box corner.

  PinCamera.objects = {standing_pin, cup(205, 82, 40, 80)};
  capture();
  capture();
  expect_grip("PIN X OK", 0, -38); // A Cup beside a Pin is not attached.
  PinCamera.objects = {standing_pin, cup(160, 194, 40, 80)};
  capture();
  capture();
  expect_grip("PIN X OK", 0, -38); // Same column but clear space between pieces.
  PinCamera.objects = {standing_pin, cup(160, 157, 40, 80)};
  capture();
  expect_idle("AIM CHECK"); // Just touching edges can also be two separate pieces.
  PinCamera.objects = {standing_pin, cup(160, 140, 40, 80, 50)};
  capture();
  expect_idle("AIM CHECK"); // A weak Cup should not be taken as evidence for a bare Pin.
  PinCamera.objects = {standing_pin, standing_cup, pin(163, 197, 20, 70)};
  capture();
  expect_idle("AIM CHECK"); // Two Pins could be in opposite ends of the same Cup.
  PinCamera.objects = {standing_pin, standing_cup, cup(162, 138, 40, 80)};
  capture();
  expect_idle("AIM CHECK"); // One Pin near two Cup openings.
  PinCamera.objects = {cup(5, 140, 40, 80), pin(5, 82, 20, 70)};
  capture();
  expect_idle("AIM CHECK"); // Cropped Cup.
  PinCamera.objects = {horiz_pin, horiz_cup, pin(161, 180, 18, 60, 1)};
  capture();
  capture();
  expect_grip("PIN X OK", 1, 60); // A pair elsewhere must not change this Pin's grip.

  wrong_model.id = 4;
  wrong_model.className = "GreenCube";
  PinCamera.objects = {standing_pin, wrong_model};
  capture();
  capture();
  expect_grip("PIN X OK", 0, -38);
  PinCamera.objects = {standing_cup, weak_pin};
  capture();
  expect_idle("AIM NO PIN");
  PinCamera.objects.clear();
  capture();
  expect_idle("AIM NO PIN");
  PinCamera.online = false;
  capture();
  expect_idle("AIM NO CAM");
  PinCamera.online = true;
  PinCamera.objects = {pin(240, 160, 20, 55)};
  capture();
  expect_idle("AIM WAIT");
  capture();
  assert(PinCamera.enables == 2 && aim().turn_pct > 0);
  const auto manual = pin_aim::steering(UpAction::aim, pressed_ms, -11, false);
  assert(manual.turn_pct == -11 && !manual.status && !manual.offset.visible);
  assert(!pin_aim::steering(UpAction::none, pressed_ms, 0, false).status);
  assert(!pin_aim::steering(UpAction::aim, pressed_ms, 0, true).status);
  pressed_ms = ++timer::now;
  expect_idle("AIM WAIT"); // Quick release/re-press cannot reuse the previous command.
  capture();
  timer::now += 151;
  expect_idle("AIM WAIT"); // Camera stall.
  capture();
  expect_idle("AIM WAIT"); // A stale sample cannot confirm a new target.
  capture();
  expect_grip("PIN RIGHT", 80, 40);
  const int reads = PinCamera.snapshots;
  ++timer::now;
  pin_aim::poll_camera(true);
  pin_aim::poll_camera(false);
  assert(PinCamera.snapshots == reads);
  capture();
  expect_idle("AIM WAIT"); // First read on a new hold after the supervisor saw release.

}
''')
    binary = tmp / "check"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++11", "-I", str(tmp),
                    "-I", str(ROOT / "include"), str(tmp / "check.cpp"),
                    str(ROOT / "src/pin_aim.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("Pin and Cup rim selection, ambiguity, driver handoff and camera recovery passed.")
