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
  bool online = false, read_error = false;
  int snapshots = 0, enables = 0;
  bool installed() { return online; }
  void modelDetection(bool on) { if (on) ++enables; }
  int takeSnapshot(int kind, int count) {
    ++snapshots;
    if (read_error) return -1;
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
  assert(press(false, 500, false) == UpAction::none); // Ignore a press carried into driver mode.
  assert(press(true, 600, true) == UpAction::none);
  assert(press(false, 650, true) == UpAction::aim); // A tap wins even with a completed run.
  assert(press(false, 850, true) == UpAction::aim); // Hands off the button.
  assert(press(true, 900, true) == UpAction::none); // Second press cancels immediately.
  assert(press(false, 950, true) == UpAction::none);
  assert(press(true, 1000, true) == UpAction::none);
  assert(press(true, 1600, true) == UpAction::none);
  assert(press(false, 1601, true) == UpAction::send_run);
  assert(press(false, 1602, true) == UpAction::none);
  assert(press(true, 1650, false) == UpAction::none);
  assert(press(false, 2350, true) == UpAction::aim); // A run finishing mid-press cannot claim Up.
  assert(button.update(true, false, false, 2400) == UpAction::none); // Calibration/countdown.
  assert(press(true, 2450, false) == UpAction::none);
  assert(press(false, 2500, false) == UpAction::none);
  assert(press(true, 2600, false) == UpAction::none);
  assert(press(false, 2610, false) == UpAction::aim);
  button.cancel();
  assert(press(false, 2620, false) == UpAction::none);

  uint32_t session = 3000;
  timer::now = session;
  auto aim = [&] { return pin_aim::steering(UpAction::aim, session, 0, false); };
  auto capture = [&] { timer::now += 50; pin_aim::poll_camera(session); };
  auto expect_idle = [&](const char* status) {
    const auto result = aim();
    assert(!result.close_claw && result.turn_pct == 0 && !std::strcmp(result.status, status) && !result.readout.piece);
  };
  auto expect_aim = [&](const char* piece, int x_error) {
    const auto result = aim();
    assert(result.readout.piece && !std::strcmp(result.readout.piece, piece));
    assert(!result.close_claw && result.readout.x_error == x_error);
    if (std::abs(x_error) <= 8) {
      assert(!std::strcmp(result.status, "AIM CENTER") && result.turn_pct == 0);
    } else if (x_error > 0) {
      assert(!std::strcmp(result.status, "AIM RIGHT") && result.turn_pct > 0 && result.turn_pct <= 20);
    } else {
      assert(!std::strcmp(result.status, "AIM LEFT") && result.turn_pct < 0 && result.turn_pct >= -20);
    }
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
  expect_aim("PIN", 30);

  for (int id = 0; id < 4; ++id) {
    auto left = pin(130, 115, 30, 55, id, 65);
    left.className = "PIN";
    PinCamera.objects = {left, pin(190, 110, 10, 40, id, 65)};
    capture();
    capture();
    expect_aim("PIN", -30); // Equally far from center. Larger Pin wins.
  }
  PinCamera.objects = {pin(0, 120, 25, 30)};
  capture();
  capture();
  assert(aim().turn_pct == -20);
  PinCamera.objects[0].centerX = 320;
  capture();
  capture();
  assert(aim().turn_pct == 20);

  // The exposed Pin is right of center and the Cup lip is left of center.
  // Acquiring or losing the Cup must never interrupt or reverse the turn.
  const Object horiz_pin = pin(174, 100, 70, 20);
  const Object horiz_cup = cup(108, 100, 80, 40);
  PinCamera.objects = {horiz_pin};
  capture();
  capture();
  expect_aim("PIN", 14);
  const float pin_turn = aim().turn_pct;
  PinCamera.objects = {horiz_cup, horiz_pin};
  capture();
  expect_aim("C+P", 14);
  assert(aim().turn_pct == pin_turn);
  PinCamera.objects = {horiz_pin};
  capture();
  expect_aim("PIN", 14);
  auto weak_cup = horiz_cup;
  weak_cup.score = 50;
  PinCamera.objects = {horiz_pin, weak_cup};
  capture();
  expect_aim("C+P?", 14);
  assert(aim().turn_pct == pin_turn);

  PinCamera.objects = {cup(185, 100, 80, 40), pin(120, 100, 70, 20)};
  capture();
  capture();
  expect_aim("C+P", -40);

  const auto standing_pin = pin(160, 82, 20, 70);
  const auto standing_cup = cup(160, 140, 40, 80);
  PinCamera.objects = {standing_pin};
  capture();
  capture();
  expect_aim("PIN", 0);
  PinCamera.objects = {standing_cup, standing_pin};
  capture();
  capture();
  expect_aim("C+P", 0);
  PinCamera.objects = {standing_cup, pin(160, 80, 20, 40)};
  capture();
  capture();
  expect_aim("C+P", 0); // Half the Pin is visible at the lip.
  PinCamera.objects = {standing_cup, pin(160, 198, 20, 70)};
  capture();
  expect_aim("C+P", 0); // Large change in height, same heading, no reacquisition.
  PinCamera.objects = {cup(130, 150, 85, 85), pin(174, 106, 64, 64)};
  capture();
  capture();
  expect_aim("C+P", 14); // Diagonal assembly.

  PinCamera.objects = {standing_pin, cup(205, 82, 40, 80)};
  capture();
  capture();
  expect_aim("PIN", 0); // A Cup beside a Pin is not attached.
  PinCamera.objects = {standing_pin, cup(160, 194, 40, 80)};
  capture();
  capture();
  expect_aim("PIN", 0); // Same column but clear space between pieces.
  PinCamera.objects = {standing_pin, cup(160, 157, 40, 80)};
  capture();
  expect_aim("C+P?", 0); // Edges that only touch can belong to separate pieces.
  PinCamera.objects = {standing_pin, cup(160, 140, 40, 80, 50)};
  capture();
  expect_aim("C+P?", 0);
  PinCamera.objects = {standing_pin, standing_cup, pin(163, 197, 20, 70)};
  capture();
  expect_aim("C+P?", 0); // Two Pins could be in opposite ends of the same Cup.
  PinCamera.objects = {standing_pin, standing_cup, cup(162, 138, 40, 80)};
  capture();
  expect_aim("C+P?", 0); // One Pin near two Cup openings.
  PinCamera.objects = {cup(5, 140, 40, 80), pin(5, 82, 20, 70)};
  capture();
  expect_idle("AIM WAIT"); // A large horizontal jump needs a second sighting.
  capture();
  expect_aim("C+P?", -155); // Cropped Cup, visible Pin still supplies a heading.
  PinCamera.objects = {horiz_pin, horiz_cup, pin(147, 180, 18, 60, 1)};
  capture();
  capture();
  expect_aim("PIN", -13); // Selected by Pin centers, even when the other Cup lip is closer.

  wrong_model.id = 4;
  wrong_model.className = "GreenCube";
  PinCamera.objects = {standing_pin, wrong_model};
  capture();
  capture();
  expect_aim("PIN", 0);
  for (int x : {152, 160, 168, 169}) {
    PinCamera.objects = {pin(x, 235, 20, 8)};
    capture();
    expect_aim("PIN", x - 160); // Both deadband edges, and just outside.
  }

  auto yellow = pin(18, 115, 36, 80, 3, 98);
  yellow.className = "Yellow Pin";
  PinCamera.objects = {yellow, cup(54, 224, 67, 27, 62)};
  capture();
  capture();
  expect_aim("PIN", -142); // Measured USB frame. The distant Cup has no effect.
  assert(aim().turn_pct == -20);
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
  const auto manual = pin_aim::steering(UpAction::aim, session, -11, false);
  assert(manual.turn_pct == -11 && !manual.status && !manual.readout.piece);
  assert(!pin_aim::steering(UpAction::none, session, 0, false).status);
  assert(!pin_aim::steering(UpAction::aim, session, 0, true).status);
  session = ++timer::now;
  expect_idle("AIM WAIT"); // Quick release/re-press cannot reuse the previous command.
  capture();
  timer::now += 151;
  expect_idle("AIM WAIT"); // Camera stall.
  capture();
  expect_idle("AIM WAIT"); // A stale sample cannot confirm a new target.
  capture();
  expect_aim("PIN", 80);
  const int reads = PinCamera.snapshots;
  ++timer::now;
  pin_aim::poll_camera(session);
  pin_aim::poll_camera(0);
  assert(PinCamera.snapshots == reads);
  capture();
  expect_idle("AIM WAIT"); // First read on a new session after the supervisor saw it turn off.

  auto expect_close = [&](const char* reason) {
    const auto result = aim();
    assert(result.close_claw && result.turn_pct == 0 && !std::strcmp(result.status, reason));
  };
  auto rearm = [&] { session = ++timer::now; };
  const auto far_pin = pin(160, 150, 25, 80);
  const auto near_pin = pin(160, 150, 45, 120);

  rearm();
  PinCamera.objects.clear();
  for (int i = 0; i < 5; ++i) { capture(); expect_idle("AIM NO PIN"); }
  PinCamera.objects = {pin(160, 150, 45, 119)};
  capture(); expect_idle("AIM WAIT");
  capture(); expect_aim("PIN", 0);
  PinCamera.objects = {near_pin};
  capture(); expect_aim("PIN", 0); // One large box does not close the claw.
  capture(); expect_close("GRAB NEAR");
  assert(!pin_aim::steering(UpAction::none, session, 0, false).close_claw);
  assert(!pin_aim::steering(UpAction::aim, session, 7, false).close_claw);
  assert(!pin_aim::steering(UpAction::aim, session, 0, true).close_claw);
  rearm(); expect_idle("AIM WAIT");
  PinCamera.objects = {far_pin};
  capture(); expect_idle("AIM WAIT");
  capture(); expect_aim("PIN", 0);
  PinCamera.objects = {near_pin}; capture(); expect_aim("PIN", 0);
  PinCamera.objects.clear(); capture(); expect_idle("AIM NO PIN");
  PinCamera.objects = {far_pin}; capture(); expect_aim("PIN", 0); // Flicker cleared the missing count.
  PinCamera.objects.clear();
  capture(); expect_idle("AIM NO PIN");
  capture(); expect_idle("AIM NO PIN"); // Driver loops reading the same snapshot cannot increment it.
  for (int i = 0; i < 8; ++i) expect_idle("AIM NO PIN");
  capture(); expect_close("GRAB LOST");

  // A disconnected, failed, or stalled stream cannot turn a prior lock into a close.
  for (int fault = 0; fault < 3; ++fault) {
    rearm(); PinCamera.objects = {far_pin};
    capture(); capture(); expect_aim("PIN", 0);
    PinCamera.objects.clear();
    capture(); capture();
    if (fault == 0) PinCamera.online = false;
    if (fault == 1) PinCamera.read_error = true;
    if (fault == 2) timer::now += 151;
    capture(); expect_idle(fault == 2 ? "AIM NO PIN" : "AIM NO CAM");
    PinCamera.read_error = false; PinCamera.online = true;
    for (int i = 0; i < 4; ++i) { capture(); expect_idle("AIM NO PIN"); }
  }
  // A field-period or manual-override reset must work even if the camera never polled while off.
  PinCamera.objects = {far_pin}; capture(); capture(); expect_aim("PIN", 0);
  PinCamera.objects.clear(); capture(); capture();
  rearm(); capture(); expect_idle("AIM NO PIN");
  const int idle_reads = PinCamera.snapshots;
  for (int i = 0; i < 4; ++i) { timer::now += 50; pin_aim::poll_camera(0); }
  assert(PinCamera.snapshots == idle_reads);

}
''')
    binary = tmp / "check"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++11", "-I", str(tmp),
                    "-I", str(ROOT / "include"), str(tmp / "check.cpp"),
                    str(ROOT / "src/pin_aim.cpp"), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
print("Tap-to-arm, near/lost auto-grab, Pin heading, Cup indicators and camera recovery passed.")
