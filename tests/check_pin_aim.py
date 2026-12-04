#!/usr/bin/env python3
"""Exercise the driver button and the real Pin steering code with a fake camera."""
import os
import re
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
#include <mutex>
#include <cmath>
#include "JAR-Template/util.h"
namespace vex {
using mutex = std::mutex;
struct timer {
  static uint32_t now;
  static uint32_t system() { return now; }
};
struct aivision {
  static constexpr int ALL_AIOBJS = 100;
  static constexpr int ALL_COLORS = 101;
  struct colordesc { colordesc(int,int,int,int,float,float) {} };
  void colorDetection(bool) {}
  void set(const colordesc&) {}
  struct object {
    int id;
    const char* className;
    int16_t centerX, centerY, width, height, score;
    bool exists;
  };
  std::vector<object> objects, model_objects, colors;
  bool online = false, read_error = false, color_read_error = false;
  int snapshots = 0, enables = 0;
  bool installed() { return online; }
  void modelDetection(bool on) { if (on) ++enables; }
  int takeSnapshot(int kind, int count) {
    objects = kind == ALL_AIOBJS ? model_objects : colors;
    if (kind == ALL_AIOBJS) ++snapshots;
    if (read_error || (kind == ALL_COLORS && color_read_error)) return -1;
    return std::min(count, static_cast<int>(objects.size()));
  }
};
}
using namespace vex;
extern aivision PinCamera;
''')
    (tmp / "check.cpp").write_text(r'''
#include "vex.h"
#include "pin_aim.h"
#include "drive_assist.h"
#include <cassert>
#include <cstdio>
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
  pin_aim::TurnGuard guard;
  auto guarded = [&](float turn, uint32_t now, const char* mode) {
    pin_aim::Steering command{turn, mode, {}, 17, false};
    guard.apply(command, now);
    assert(command.lift_pct == 17);
    return command;
  };
  assert(guarded(12, 100, "AIM RIGHT").turn_pct == 12);
  guarded(0, 800, "AIM RIGHT");
  guarded(-12, 2000, "AIM RIGHT");
  assert(!std::strcmp(guarded(12, 3100, "AIM RIGHT").status, "AIM LIMIT"));
  assert(guarded(-15, 3110, nullptr).turn_pct == -15);
  guard.reset_budget();
  guard.sample_temperature(50);
  assert(guarded(12, 3200, "AIM RIGHT").turn_pct == 0);
  guard.reset_budget();
  guard.sample_temperature(48);
  assert(!std::strcmp(guarded(12, 3300, "AIM RIGHT").status, "AIM HOT"));
  guard.sample_temperature(45);
  assert(guarded(12, 3400, "AIM RIGHT").turn_pct == 12);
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
    assert(!result.close_claw && result.lift_pct == 0 && result.turn_pct == 0 && !std::strcmp(result.status, status) && !result.readout.piece);
  };
  auto expect_hold = [&](int x_error) {
    const auto result = aim();
    assert(!std::strcmp(result.status, "AIM HOLD") && result.readout.piece);
    assert(result.readout.x_error == x_error && !result.close_claw && result.lift_pct == 0 && result.turn_pct == 0);
  };
  auto expect_aim = [&](const char* piece, int x_error) {
    const auto result = aim();
    if (!result.readout.piece || std::strcmp(result.readout.piece, piece) || result.readout.x_error != x_error)
      std::fprintf(stderr, "t=%u expected %s at %+d, got %s (%s) at %+d\n", timer::now, piece, x_error,
                   result.status, result.readout.piece ? result.readout.piece : "-", result.readout.x_error);
    assert(result.readout.piece && !std::strcmp(result.readout.piece, piece));
    assert(!result.close_claw && result.readout.x_error == x_error);
    if (result.turn_pct == 0 && std::abs(x_error) > 8) std::fprintf(stderr, "paused t=%u Xerror=%d %s\n", timer::now, x_error, result.status);
    if (std::abs(x_error) <= 8) {
      assert(!std::strcmp(result.status, "AIM CENTER") && result.turn_pct == 0);
    } else if (x_error > 0) {
      assert(!std::strcmp(result.status, "AIM RIGHT") && result.turn_pct > 0 && result.turn_pct <= 38);
    } else {
      assert(!std::strcmp(result.status, "AIM LEFT") && result.turn_pct < 0 && result.turn_pct >= -38);
    }
  };

  capture();
  expect_idle("AIM NO CAM");
  PinCamera.online = true;
  auto wrong_model = pin(160, 120, 25, 30, 1);
  wrong_model.className = "blueRing";
  auto weak_pin = pin(162, 120, 20, 20, 0, 20);
  PinCamera.model_objects = {cup(25, 170, 30, 60), wrong_model, weak_pin,
                       pin(65, 65, 14, 50), pin(190, 125, 20, 60)};
  capture(); expect_aim("PIN", 30);
  capture();
  assert(PinCamera.enables == 1 && aim().turn_pct > 16 && aim().turn_pct < 17);
  expect_aim("PIN", 30);

  for (int id = 0; id < 4; ++id) {
    auto left = pin(130, 115, 30, 55, id, 65);
    left.className = "PIN";
    PinCamera.model_objects = {left, pin(190, 110, 10, 40, id, 65)};
    session = ++timer::now;
    capture();
    capture();
    expect_aim("PIN", -30); // Equally far from center. Larger Pin wins.
  }
  PinCamera.model_objects = {pin(0, 120, 25, 30)};
  capture();
  capture();
  assert(aim().turn_pct < 0 && -aim().turn_pct <= vision_tuning::first_turn_limit_pct + 4);
  PinCamera.model_objects[0].centerX = 320;
  capture();
  capture();
  assert(aim().turn_pct > 0 && aim().turn_pct <= vision_tuning::far_turn_limit_pct);

  // Exercise the same camera -> driver assist -> left/right voltage path as usercontrol.
  DriveAssist drive;
  for (int x : {210, 160, 110}) {
    PinCamera.model_objects = {pin(x, 110, 24, 58)};
    capture(); capture();
    const auto command = drive.step(0, aim().turn_pct, false, 0, true, 0, timer::now);
    float left, right;
    arcade_voltage_mix(command.forward_pct, command.turn_pct, left, right);
    assert(left == -right);
    if (x > 160) assert(left > 0);
    if (x < 160) assert(left < 0);
    if (x == 160) assert(left == 0);
  }

  // The exposed Pin is right of center and the Cup lip is left of center.
  // Acquiring or losing the Cup must never interrupt or reverse the turn.
  const Object horiz_pin = pin(174, 100, 70, 20);
  const Object horiz_cup = cup(108, 100, 80, 40);
  PinCamera.model_objects = {horiz_pin};
  capture();
  capture();
  expect_aim("PIN", 14);
  assert(aim().readout.center_y == horiz_pin.centerY);
  PinCamera.model_objects = {pin(horiz_pin.centerX, 240, 70, 20)};
  capture(); expect_aim("PIN", 14);
  assert(aim().readout.center_y == 240);
  const float pin_turn = aim().turn_pct;
  PinCamera.model_objects = {horiz_cup, horiz_pin};
  capture();
  expect_aim("C+P", 14);
  assert(aim().turn_pct == pin_turn && pin_turn >= 10.0f);
  PinCamera.model_objects = {horiz_pin};
  capture();
  expect_aim("PIN", 14);
  auto weak_cup = horiz_cup;
  weak_cup.score = 50;
  PinCamera.model_objects = {horiz_pin, weak_cup};
  capture();
  expect_aim("C+P?", 14); // Visible weak Cup evidence.
  assert(aim().turn_pct == pin_turn);

  PinCamera.model_objects = {cup(185, 100, 80, 40), pin(120, 100, 70, 20)};
  capture();
  capture();
  expect_aim("C+P", -40);

  const auto standing_pin = pin(160, 82, 20, 70);
  const auto standing_cup = cup(160, 140, 40, 80);
  PinCamera.model_objects = {standing_pin};
  capture();
  capture();
  expect_aim("PIN", 0);
  PinCamera.model_objects = {standing_cup, standing_pin};
  capture();
  capture();
  expect_aim("C+P", 0);
  PinCamera.model_objects = {standing_cup, pin(160, 80, 20, 40)};
  capture();
  capture();
  expect_aim("C+P", 0); // Half the Pin is visible at the lip.
  PinCamera.model_objects = {standing_cup, pin(160, 198, 20, 70)};
  capture();
  expect_aim("C+P", 0); // Large change in height, same heading, no reacquisition.
  PinCamera.model_objects = {cup(130, 150, 85, 85), pin(174, 106, 64, 64)};
  capture();
  capture();
  expect_aim("C+P", 14); // Diagonal assembly.

  PinCamera.model_objects = {standing_pin, cup(205, 82, 40, 80)};
  capture();
  capture();
  expect_aim("PIN", 0); // A Cup beside a Pin is not attached.
  PinCamera.model_objects = {standing_pin, cup(160, 194, 40, 80)};
  capture();
  capture();
  expect_aim("PIN", 0); // Same column but clear space between pieces.
  PinCamera.model_objects = {standing_pin, cup(160, 157, 40, 80)};
  capture();
  expect_aim("C+P?", 0); // Edges that only touch can belong to separate pieces.
  PinCamera.model_objects = {standing_pin, cup(160, 140, 40, 80, 50)};
  capture();
  expect_aim("C+P?", 0);
  PinCamera.model_objects = {standing_pin, standing_cup, pin(163, 197, 20, 70)};
  capture();
  expect_aim("C+P?", 0); // Two Pins could be in opposite ends of the same Cup.
  PinCamera.model_objects = {standing_pin, standing_cup, cup(162, 138, 40, 80)};
  capture();
  expect_aim("C+P?", 0); // One Pin near two Cup openings.
  PinCamera.model_objects = {cup(5, 140, 40, 80), pin(5, 82, 20, 70)};
  capture();
  expect_idle("AIM WAIT"); // A large horizontal jump needs a second sighting.
  capture();
  expect_aim("C+P?", -155); // Cropped Cup, visible Pin still supplies a heading.
  PinCamera.model_objects = {horiz_pin, horiz_cup, pin(147, 180, 18, 60, 1)};
  capture();
  capture();
  expect_aim("C+P", 14); // Larger Pin wins despite one extra pixel of horizontal error.

  wrong_model.id = 4;
  wrong_model.className = "GreenCube";
  PinCamera.model_objects = {standing_pin, wrong_model};
  capture();
  capture();
  expect_aim("PIN", 0);
  for (int x : {152, 160, 168, 169}) {
    PinCamera.model_objects = {pin(x, 235, 20, 8)};
    capture();
    if (x == 169 && !aim().turn_pct) { expect_hold(9); capture(); }
    expect_aim("PIN", x - 160); // Both deadband edges, and just outside.
  }

  auto yellow = pin(18, 115, 36, 80, 3, 98);
  yellow.className = "Yellow Pin";
  PinCamera.model_objects = {yellow, cup(54, 224, 67, 27, 62)};
  capture();
  capture();
  expect_aim("PIN", -142); // Measured USB frame. The distant Cup has no effect.
  assert(aim().turn_pct < 0 && -aim().turn_pct <= vision_tuning::first_turn_limit_pct + 4);
  PinCamera.model_objects = {standing_cup, weak_pin};
  capture();
  expect_hold(-142);
  PinCamera.model_objects.clear();
  capture();
  expect_hold(-142);
  const int enables_before_disconnect = PinCamera.enables;
  PinCamera.online = false;
  capture();
  expect_idle("AIM NO CAM");
  PinCamera.online = true;
  PinCamera.model_objects = {pin(240, 160, 20, 55)};
  capture(); expect_aim("PIN", 80);
  capture();
  assert(PinCamera.enables == enables_before_disconnect + 1 && aim().turn_pct > 0);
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
  expect_aim("PIN", 80); // First fresh high-confidence sighting can steer again.
  capture();
  expect_aim("PIN", 80);
  const int reads = PinCamera.snapshots;
  ++timer::now;
  pin_aim::poll_camera(session);
  pin_aim::poll_camera(0);
  assert(PinCamera.snapshots == reads);
  capture();
  expect_aim("PIN", 80); // Fresh snapshot in the new session.

  auto expect_close = [&](const char* reason) {
    const auto result = aim();
    assert(result.close_claw && result.turn_pct == 0 && !std::strcmp(result.status, reason));
  };
  auto rearm = [&] { session = ++timer::now; };
  // Accept a new session's own sample even in the millisecond the button toggles.
  rearm(); expect_idle("AIM WAIT");
  PinCamera.model_objects = {pin(280, 150, 45, 120, 0, 75)};
  pin_aim::poll_camera(session);
  expect_aim("PIN", 120);
  assert(aim().turn_pct == vision_tuning::first_turn_limit_pct && !aim().close_claw);
  PinCamera.model_objects.clear(); capture(); expect_hold(120);
  rearm(); PinCamera.model_objects = {pin(280, 150, 45, 120, 0, 74)};
  pin_aim::poll_camera(session); expect_aim("PIN", 120);
  timer::now += 29; pin_aim::poll_camera(session); assert(aim().turn_pct == vision_tuning::first_turn_limit_pct);
  ++timer::now; pin_aim::poll_camera(session); expect_aim("PIN", 120); // Near but off to one side.
  const auto far_pin = pin(160, 150, 25, 80);
  const auto near_pin = pin(160, 150, 45, 120);

  rearm();
  PinCamera.model_objects.clear();
  for (int i = 0; i < 5; ++i) { capture(); expect_idle("AIM NO PIN"); }
  PinCamera.model_objects = {pin(160, 150, 45, 119)};
  capture(); expect_aim("PIN", 0);
  capture(); expect_aim("PIN", 0);
  PinCamera.model_objects = {near_pin};
  capture(); expect_aim("PIN", 0); // One large box does not close the claw.
  capture(); expect_close("GRAB NEAR");
  assert(!pin_aim::steering(UpAction::none, session, 0, false).close_claw);
  assert(!pin_aim::steering(UpAction::aim, session, 7, false).close_claw);
  assert(!pin_aim::steering(UpAction::aim, session, 0, true).close_claw);
  rearm(); expect_idle("AIM WAIT");
  PinCamera.model_objects = {far_pin};
  capture(); expect_aim("PIN", 0);
  capture(); expect_aim("PIN", 0);
  PinCamera.model_objects = {near_pin}; capture(); expect_aim("PIN", 0);
  PinCamera.model_objects.clear(); capture(); expect_hold(0);
  PinCamera.model_objects = {pin(161, 150, 25, 80, 0, 53), pin(160, 120, 20, 40, 1)};
  capture(); expect_aim("PIN", 1); // Keep the original Pin across a confidence dip.
  PinCamera.model_objects.clear();
  for (int i = 0; i < 7; ++i) { capture(); expect_hold(1); }
  capture(); expect_idle("AIM NO PIN"); // A distant Pin leaving the frame does not close.
  for (const int x : {220, 160}) {
    rearm(); PinCamera.model_objects = {pin(x, 150, 25, 100)};
    capture(); capture(); expect_aim("PIN", x - 160);
    PinCamera.model_objects.clear();
    for (int i = 0; i < 7; ++i) { capture(); expect_hold(x - 160); }
    capture();
    if (x == 160) expect_close("GRAB LOST");
    else expect_idle("AIM NO PIN"); // Off to the side instead of between the jaws.
  }

  // An intermittent medium-confidence target can acquire, then alternate hits
  // and misses without clearing the readout or closing from cached coordinates.
  rearm(); const auto intermittent = pin(190, 120, 30, 125, 0, 70);
  PinCamera.model_objects = {intermittent}; capture(); expect_aim("PIN", 30);
  PinCamera.model_objects.clear();
  for (int i = 0; i < 5; ++i) { capture(); expect_hold(30); }
  PinCamera.model_objects = {pin(192, 120, 30, 125, 0, 52), pin(160, 120, 30, 125, 1)};
  capture(); expect_aim("PIN", 32); // Return after 250 ms, despite a brighter competing Pin.
  for (int i = 0; i < 12; ++i) {
    PinCamera.model_objects = {intermittent}; capture(); expect_aim("PIN", 30);
    PinCamera.model_objects.clear(); capture(); expect_hold(30);
  }
  PinCamera.model_objects = {pin(160, 120, 30, 125, 1)};
  capture(); expect_hold(30); // A competitor during a dropout does not steal the lock.
  PinCamera.model_objects = {intermittent}; capture(); expect_aim("PIN", 30);
  PinCamera.online = false; capture(); expect_idle("AIM NO CAM");
  PinCamera.online = true;
  rearm();
  auto sight = [&](int x) { PinCamera.model_objects = {pin(x, 120, 20, 70)}; capture(); };
  sight(171); expect_aim("PIN", 11);
  sight(149); expect_hold(-11);
  for (int i = 0; i < 4; ++i) expect_hold(-11); // Driver reads cannot confirm a reversal.
  sight(171); expect_aim("PIN", 11); // One wrong-side frame never reversed the wheels.
  sight(149); expect_hold(-11);
  sight(148); expect_aim("PIN", -12); // Sustained opposite-side error can correct.
  // Vertical visual servo, including actual Cup rim rather than visible Pin center.
  rearm(); PinCamera.model_objects = {pin(160, 85, 30, 120)};
  capture(); assert(aim().lift_pct == 0 && !aim().close_claw);
  capture(); assert(aim().lift_pct > 0 && aim().lift_pct == vision_tuning::lift_max_pct && !aim().close_claw);
  PinCamera.model_objects.clear(); capture(); assert(aim().lift_pct == 0 && !aim().close_claw);
  PinCamera.model_objects = {pin(160, 200, 30, 120)};
  capture(); assert(aim().lift_pct < 0 && !aim().close_claw);
  PinCamera.model_objects = {pin(160, 82, 20, 70), cup(160, 140, 40, 80)};
  capture(); capture();
  assert(!std::strcmp(aim().readout.piece, "C+P") && aim().readout.center_y == 100 && aim().lift_pct > 0);
  PinCamera.model_objects.push_back(cup(162, 138, 40, 80));
  capture(); assert(!std::strcmp(aim().readout.piece, "C+P?") && aim().lift_pct == 0 && !aim().close_claw);
  // Upward image motion (Y decreasing) can briefly continue the lift through
  // a valid visual dropout. Repeated driver reads never extend the deadline.
  auto rising_target = [&] {
    rearm(); PinCamera.colors.clear();
    PinCamera.online = true; PinCamera.read_error = PinCamera.color_read_error = false;
    for (int y : {135, 125, 115, 105}) {
      PinCamera.model_objects = {pin(160, y, 20, 60)};
      capture();
    }
  };
  rising_target();
  const uint32_t last_lift_seen = timer::now;
  PinCamera.model_objects.clear(); capture();
  const auto predicted = aim();
  assert(predicted.lift_pct > 0 && predicted.lift_pct <= vision_tuning::lift_predict_max_pct);
  assert(predicted.turn_pct == 0 && !predicted.close_claw && !std::strcmp(predicted.status, "AIM PREDICT"));
  assert(predicted.readout.center_y < 105 && predicted.readout.center_y >= 105 - vision_tuning::lift_predict_max_px);
  assert(pin_aim::steering(UpAction::none, session, 0, false).lift_pct == 0);
  assert(pin_aim::steering(UpAction::aim, session, 15, false).lift_pct == 0);
  assert(pin_aim::steering(UpAction::aim, session, 0, true).lift_pct == 0);
  timer::now = last_lift_seen + vision_tuning::lift_predict_ms;
  assert(aim().lift_pct == 0 && !aim().close_claw);
  capture(); assert(aim().lift_pct == 0);

  // Fresh observations replace prediction immediately, including downward
  // lift commands; a new pickup session cannot reuse an old upward trend.
  rising_target(); PinCamera.model_objects.clear(); capture();
  PinCamera.model_objects = {pin(160, 200, 20, 60)}; capture();
  assert(aim().lift_pct < 0 && !aim().close_claw);
  rearm(); PinCamera.model_objects.clear(); capture(); assert(aim().lift_pct == 0);

  // Still, downward, noisy, reversing, or too-short tracks must not predict.
  for (const auto& rows : std::vector<std::vector<int>>{
           {135, 135, 135, 135}, {105, 115, 125, 135},
           {135, 134, 133, 132}, {135, 125, 115, 117}, {135, 125}}) {
    rearm();
    for (int y : rows) { PinCamera.model_objects = {pin(160, y, 20, 60)}; capture(); }
    PinCamera.model_objects.clear(); capture();
    assert(aim().lift_pct == 0 && !aim().close_claw);
  }
  for (int fault = 0; fault < 6; ++fault) {
    rising_target();
    if (fault == 0) PinCamera.online = false;
    if (fault == 1) PinCamera.read_error = true;
    if (fault == 2) PinCamera.model_objects = {pin(160, 95, 20, 60, 1)}; // Different Pin.
    if (fault == 3) PinCamera.model_objects = {pin(160, 95, 20, 60, 0, 53)}; // Weak grip evidence.
    if (fault == 4) { PinCamera.model_objects.clear(); PinCamera.color_read_error = true; }
    if (fault == 5) PinCamera.model_objects = {pin(160, 82, 20, 70), cup(160, 140, 40, 80)};
    capture();
    PinCamera.online = true; PinCamera.read_error = PinCamera.color_read_error = false;
    PinCamera.model_objects.clear(); capture();
    assert(aim().lift_pct == 0 && !aim().close_claw);
  }
  // Fresh, anchored color rows take precedence over prediction. Their upward
  // motion can extend the measured history, but downward motion clears it.
  for (bool reverse_color : {false, true}) {
    rearm();
    for (int y : {135, 125, 115, 105}) {
      PinCamera.model_objects = {pin(160, y, 20, 60)};
      PinCamera.colors = {pin(160, y + 5, 12, 20, 1)};
      capture();
    }
    PinCamera.model_objects.clear();
    PinCamera.colors = {pin(160, 85, 12, 20, 1)}; capture();
    PinCamera.colors = {pin(160, reverse_color ? 100 : 75, 12, 20, 1)}; capture();
    assert(!std::strcmp(aim().readout.piece, "COLOR") && aim().lift_pct > 0);
    PinCamera.colors.clear(); capture();
    assert((aim().lift_pct > 0) == !reverse_color);
    assert(aim().turn_pct == 0 && !aim().close_claw);
  }
  // Moving away from an otherwise close/aligned sighting invalidates blind
  // lost-target closing; a predicted row is never evidence of a pickup.
  rearm();
  for (int y : {159, 155, 151, 147}) {
    PinCamera.model_objects = {pin(160, y, 40, 100)}; capture();
  }
  PinCamera.model_objects.clear(); capture(); assert(aim().lift_pct > 0);
  for (int i = 0; i < 9; ++i) { capture(); assert(!aim().close_claw); }
  // A disconnected, failed, or stalled stream cannot turn a prior lock into a close.
  for (int fault = 0; fault < 3; ++fault) {
    rearm(); PinCamera.model_objects = {far_pin};
    capture(); capture(); expect_aim("PIN", 0);
    PinCamera.model_objects.clear();
    capture(); capture();
    if (fault == 0) PinCamera.online = false;
    if (fault == 1) PinCamera.read_error = true;
    if (fault == 2) timer::now += 151;
    capture(); expect_idle(fault == 2 ? "AIM NO PIN" : (fault == 1 ? "AIM READ ERR" : "AIM NO CAM"));
    PinCamera.read_error = false; PinCamera.online = true;
    for (int i = 0; i < 4; ++i) { capture(); expect_idle("AIM NO PIN"); }
  }
  // A field-period or manual-override reset must work even if the camera never polled while off.
  PinCamera.model_objects = {far_pin}; capture(); capture(); expect_aim("PIN", 0);
  PinCamera.model_objects.clear(); capture(); capture();
  rearm(); capture(); expect_idle("AIM NO PIN");
  rearm(); PinCamera.model_objects.clear();
  const auto distant_yellow = pin(160, 110, 6, 12, 3);
  const auto nearby_yellow = pin(220, 110, 20, 36, 3);
  PinCamera.colors = {distant_yellow, nearby_yellow};
  capture(); expect_aim("COLOR", 60);
  rearm(); PinCamera.colors.clear();
  PinCamera.model_objects = {nearby_yellow, distant_yellow};
  capture(); expect_aim("PIN", 60);
  rearm(); PinCamera.model_objects.clear();
  PinCamera.colors = {pin(85, 110, 12, 20, 1), pin(190, 120, 10, 20, 3)};
  capture(); expect_aim("COLOR", 30); assert(aim().lift_pct == 0 && aim().turn_pct <= 18);
  PinCamera.colors = {pin(159, 110, 12, 20, 1), pin(201, 120, 10, 20, 3)};
  capture(); expect_aim("COLOR", 41); // Keep the yellow patch even when red moves to center.
  PinCamera.model_objects = {pin(90, 105, 30, 70)};
  capture(); capture(); expect_aim("PIN", -70); // AI owns selection, distant patches ignored.
  PinCamera.colors = {pin(95, 110, 12, 20, 1)};
  capture(); expect_aim("PIN", -70); // Learn the stripe offset.
  PinCamera.colors = {pin(101, 110, 12, 20, 1)};
  capture(); expect_aim("PIN", -64); // Fresh color updates steering between AI changes.
  PinCamera.model_objects.clear();
  PinCamera.colors = {pin(101, 160, 12, 20, 1)}; // Moved 50px out of the old AI box.
  capture(); expect_aim("COLOR", -64); assert(aim().readout.center_y == 155 && aim().lift_pct == 0);
  PinCamera.colors = {pin(101, 172, 12, 20, 1)};
  capture(); expect_aim("COLOR", -64); assert(aim().readout.center_y == 167 && aim().lift_pct < 0 && !aim().close_claw);
  for (int i = 0; i < 3; ++i) capture();
  expect_aim("COLOR", -64); assert(aim().readout.center_y == -1 && aim().lift_pct == 0);
  PinCamera.colors.clear(); capture(); expect_hold(-70);
  rearm(); PinCamera.model_objects = {pin(250, 120, 10, 32)};
  for (int n = 0; n < 10; ++n) capture();
  assert(aim().turn_pct == vision_tuning::far_turn_limit_pct);
  rearm(); PinCamera.model_objects = {pin(230, 120, 40, 100)};
  capture(); const float initial = aim().turn_pct;
  capture(); assert(aim().turn_pct <= initial + vision_tuning::turn_rise_pct_per_s * .05f);
  PinCamera.model_objects[0].centerX = 194; capture();
  assert(aim().turn_pct == 0); // At this closing speed the target will cross the deadband.
  capture(); assert(aim().turn_pct == 0); // Reading the same coordinate cannot immediately reapply power.
  PinCamera.model_objects[0].centerX = 160; capture();
  expect_aim("PIN", 0);
  const int idle_reads = PinCamera.snapshots;
  const int enables = PinCamera.enables;
  for (int i = 0; i < 4; ++i) { timer::now += 50; pin_aim::poll_camera(0); }
  assert(PinCamera.snapshots == idle_reads);
  rearm(); capture(); assert(PinCamera.enables == enables);
  PinCamera.online = false; timer::now += 201; pin_aim::poll_camera(0);
  PinCamera.online = true; timer::now += 201; pin_aim::poll_camera(0);
  assert(PinCamera.enables == enables + 1 && PinCamera.snapshots == idle_reads + 1);
  rearm(); capture(); assert(PinCamera.enables == enables + 1);

}
''')
    def run(source, name):
        binary = tmp / name
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++11", "-I", str(tmp),
                        "-I", str(ROOT / "include"), str(source),
                        str(ROOT / "src/pin_aim.cpp"), str(ROOT / "src/JAR-Template/util.cpp"), "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)

    # Use the installed calibration first, including both sides of its deadband.
    fixture = (tmp / "check.cpp").read_text().split("int main() {")[0]
    calibrated = tmp / "calibrated.cpp"
    calibrated.write_text(fixture + r"""
int main() {
  const int goal = pin_aim::claw_target_x;
  PinCamera.online = true;
  uint32_t session = 0;
  for (int dx : {-pin_aim::deadband_px - 1, 0, pin_aim::deadband_px + 1}) {
    ++session;
    PinCamera.model_objects = {pin(goal + dx, vision_tuning::pin_target_y, 45, 120)};
    for (int sample = 0; sample < 2; ++sample) {
      timer::now += 50;
      pin_aim::poll_camera(session);
      const auto result = pin_aim::steering(UpAction::aim, session, 0, false);
      assert(result.close_claw == (dx == 0 && sample == 1));
      if (!result.close_claw) {
        assert(result.readout.x_error == dx);
        assert((result.turn_pct > 0) == (dx * vision_tuning::turn_sign > 0));
        assert((result.turn_pct < 0) == (dx * vision_tuning::turn_sign < 0));
      }
    }
  }
}
""")
    run(calibrated, "calibrated")

    # The original camera recordings and edge cases use a centered camera.
    (tmp / "pin_aim.h").write_bytes((ROOT / "include/pin_aim.h").read_bytes())
    tuning = (ROOT / "include/vision_tuning.h").read_text()
    centered_tuning = re.sub(r"(claw_x_offset_px = )-?\d+", r"\g<1>0", tuning)
    (tmp / "vision_tuning.h").write_text(centered_tuning)
    run(tmp / "check.cpp", "check")

    # Calibration mode may display the same rising track, but cannot drive
    # the lift or close the claw from either observations or predictions.
    (tmp / "vision_tuning.h").write_text(centered_tuning.replace('calibration_only = false', 'calibration_only = true'))
    calibration = tmp / "calibration.cpp"
    calibration.write_text(fixture + r'''
int main() {
  PinCamera.online = true;
  for (int y : {135, 125, 115, 105, -1, -1, -1}) {
    PinCamera.model_objects = y < 0 ? std::vector<Object>{} : std::vector<Object>{pin(160, y, 20, 60)};
    timer::now += 50;
    pin_aim::poll_camera(1);
    const auto out = pin_aim::steering(UpAction::aim, 1, 0, false);
    assert(out.lift_pct == 0 && out.turn_pct == 0 && !out.close_claw);
  }
}
''')
    run(calibration, "calibration")
print("Tap-to-arm, near/lost auto-grab, Pin heading, Cup indicators, bounded lift prediction and camera recovery passed.")
