#!/usr/bin/env python3
"""Check the real Brain menu and touch calibration with simulated sensors."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="50168a-calibration-") as directory:
    tmp = Path(directory)
    (tmp / "vex.h").write_text(r'''
#pragma once
#include <algorithm>
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include "JAR-Template/odom.h"
#include "JAR-Template/util.h"
int capture_motor_printf(const char* format, ...);
#define printf capture_motor_printf
namespace vex {
enum port { PORT1 = 0 };
enum rotationUnits { deg };
enum timeUnits { msec };
enum brakeType { coast, brake, hold };
enum velocityUnits { rpm };
enum currentUnits { amp };
enum temperatureUnits { celsius };
enum class fontType { mono15, mono20 };
enum color { black, white };
extern double now;
struct timer {
  double start = 0;
  void reset() { start = now; }
  double time(timeUnits) { return now - start; }
};
struct button { bool value = false; bool pressing() { return value; } };
struct axis { int reading = 0; int value() { return reading; } };
struct controller {
  button ButtonX, ButtonY;
  axis Axis1, Axis3;
};
struct screen {
  struct Line { int x1, y1, x2, y2; };
  bool touched = false;
  int x = 0, y = 0, frames = 0;
  std::vector<std::string> lines;
  std::vector<Line> strokes;
  bool pressing() { return touched; }
  int xPosition() { return x; }
  int yPosition() { return y; }
  void setFont(fontType) {}
  template <class T> void setPenColor(T) {}
  template <class T> void setFillColor(T) {}
  void setPenWidth(int) {}
  void clearScreen(color) { lines.clear(); strokes.clear(); }
  int getStringWidth(const char* text) { return std::strlen(text) * 10; }
  void drawRectangle(int x, int y, int w, int h) {
    assert(x >= 0 && y >= 0 && x + w <= 480 && y + h <= 240);
  }
  void drawLine(int x1, int y1, int x2, int y2) {
    assert(x1 >= 0 && x1 < 480 && x2 >= 0 && x2 < 480);
    assert(y1 >= 0 && y1 < 240 && y2 >= 0 && y2 < 240);
    strokes.push_back({x1, y1, x2, y2});
  }
  void drawCircle(int x, int y, int r) {
    assert(x - r >= 0 && x + r < 480 && y - r >= 0 && y + r < 240);
  }
  void render() { ++frames; }
  void append(int x, int y, const char* format, va_list args) {
    char buffer[256]; vsnprintf(buffer, sizeof(buffer), format, args);
    assert(x >= 0 && x + getStringWidth(buffer) <= 480);
    assert(y >= 16 && y + 4 <= 240);
    lines.emplace_back(buffer);
  }
  void printAt(int x, int y, const char* format, ...) {
    va_list args; va_start(args, format); append(x, y, format, args); va_end(args);
  }
  void printAt(int x, int y, bool, const char* format, ...) {
    va_list args; va_start(args, format); append(x, y, format, args); va_end(args);
  }
};
struct brain { screen Screen; };
struct sensor {
  double reading = 0; bool connected = true, calibrating = false;
  bool installed() { return connected; }
  bool isCalibrating() { return calibrating; }
  double rotation(rotationUnits) { return reading; }
  double pitch() { return 0; }
  double roll() { return 0; }
};
struct motor {
  int smart_port;
  motor(int port = 1) : smart_port(port) {}
  int index() { return smart_port - 1; }
  int stops = 0;
  bool connected = true;
  double speed = 0;
  double amps = 0, heat = 25;
  void stop(brakeType) { ++stops; }
  bool installed() { return connected; }
  double velocity(velocityUnits) { return speed; }
  double current(currentUnits) { return amps; }
  double temperature(temperatureUnits) { return heat; }
};
struct motor_group { int count() { return 3; } };
}
enum drive_setup { ZERO_TRACKER_NO_ODOM, TANK_ONE_FORWARD_ROTATION, TANK_ONE_SIDEWAYS_ROTATION,
  TANK_TWO_ROTATION, HOLONOMIC_TWO_ROTATION };
struct Drive {
  vex::motor_group DriveL, DriveR;
  enum drive_setup drive_setup = ZERO_TRACKER_NO_ODOM;
  vex::sensor Gyro, R_ForwardTracker, R_SidewaysTracker;
  bool forward_tracker_installed() { return R_ForwardTracker.installed(); }
  double left = 0, right = 0, tracker = 0, sideways = 0;
  int stops = 0, tracker_reads = 0;
  vex::brakeType last_stop = vex::brake;
  void drive_stop(vex::brakeType mode) { ++stops; last_stop = mode; }
  double get_left_position_in() { return left; }
  double get_right_position_in() { return right; }
  double get_ForwardTracker_position() {
    if (drive_setup == TANK_ONE_SIDEWAYS_ROTATION) return (left + right) / 2;
    ++tracker_reads;
    return tracker;
  }
  double get_SidewaysTracker_position() {
    return R_SidewaysTracker.connected ? sideways : std::numeric_limits<double>::quiet_NaN();
  }
  double get_absolute_heading() { return Gyro.reading; }
  double get_unwrapped_heading() { return Gyro.reading; }
  Odom make_odometry() const {
    Odom tracker{};
    tracker.set_physical_distances(0, 7.5f);
    return tracker;
  }
};
extern Drive chassis;
extern vex::brain Brain;
extern vex::controller Controller;
extern vex::motor LF, LM, LB, RF, RM, RB;
void dr4b_hold();
''')
    (tmp / "check.cpp").write_text(r'''
#include "vex.h"
#include "calibration.h"
#include "calibration_math.h"
#include "brain_menu.h"
#include "dr4b.h"
#include "lift_page.h"
#include <cassert>
#include <limits>
std::vector<std::string> motor_logs;
int capture_motor_printf(const char* format, ...) {
  char buffer[768];
  va_list args; va_start(args, format);
  const int count = vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  motor_logs.emplace_back(buffer);
  return count;
}
double vex::now = 0;
Drive chassis;
vex::brain Brain;
vex::controller Controller;
vex::motor LF(14), LM(13), LB(12), RF(16), RM(19), RB(11);
int lift_holds = 0;
void dr4b_hold() { ++lift_holds; }
bool usb_send_running = false;
bool anti_tip_armed = true;
bool recorder_sending() { return usb_send_running; }
const Dr4bSettings dr4b_settings = {100, 60, 95, 25, 15};
int bench_calls = 0, bench_which = -1;
bool bench_up = false, bench_down = false;
void dr4b_bench(int which, bool up, bool down) {
  ++bench_calls; bench_which = which; bench_up = up; bench_down = down;
}
bool m12_plugged = true, m13_plugged = true;
bool dr4b_motor_installed(int which) { return which == 1 ? m12_plugged : m13_plugged; }
int dr4b_motor_port(int which) { return which == 1 ? 1 : 10; }
double dr4b_motor_angle(int which) { return which == 1 ? 40.0 : 41.5; }
double dr4b_angle() { return 40.75; }
bool motors_on = true;
const CalibrationConfig calibration_config = {3.25f, 360.f, 2.75f};
int selection = 0;
bool disabled = true, imu_ready = true;
bool displays(const std::string& expected) {
  for (const auto& line : Brain.Screen.lines)
    if (line.find(expected) != std::string::npos) return true;
  return false;
}
void tick() { selection = brain_menu_tick(selection, disabled, imu_ready, motors_on); }
void down(int x, int y) {
  Brain.Screen.touched = true; Brain.Screen.x = x; Brain.Screen.y = y; tick();
}
void release() { Brain.Screen.touched = false; tick(); }
void tap(int x, int y) { down(x, y); release(); }
void tap(const brain_ui::Rect& rect) { tap(rect.x + rect.width / 2, rect.y + rect.height / 2); }
void press(vex::button& button) {
  button.value = true; tick(); button.value = false; tick();
}
int main() {
  // Ordinary standalone startup must expose the Brain menu without a controller
  // or competition switch. Enabled matches and practice auton block it.
  assert(brain_menu_allowed(true, false, false));
  assert(brain_menu_allowed(false, false, true));
  assert(brain_menu_allowed(false, true, true));
  assert(!brain_menu_allowed(true, false, true));
  assert(!brain_menu_allowed(true, true, true));
  assert(!brain_menu_allowed(true, true, false));
  double suggestion = 0;
  assert(calibration_math::gyro_scale(-1086, 3, 360, suggestion));
  assert(suggestion == 362);
  assert(!calibration_math::gyro_scale(2, 1, 360, suggestion));
  assert(!calibration_math::gyro_scale(720, 1, 360, suggestion));
  assert(!calibration_math::wheel_diameter(3.25, 48, 0, suggestion));
  assert(!calibration_math::wheel_diameter(3.25, 48,
      std::numeric_limits<double>::quiet_NaN(), suggestion));
  assert(calibration_math::wheel_diameter(-2.75, 48, -50, suggestion));
  assert(suggestion < 0); // Preserve the tracker reversal setting.
  assert(!calibration_math::straight_distance(48, -48, 0));
  assert(!calibration_math::straight_distance(48, 60, 0));
  assert(!calibration_math::straight_distance(48, 48, 6));
  assert(calibration_math::straight_distance(-50, -50, 0));

  // A touch held at program startup is ignored. All following calibration
  // operations use only the Brain; there are no simulated controller A/B keys.
  down(240, 210);
  assert(selection == 0);
  release();
  Controller.Axis3.reading = 10; Controller.Axis1.reading = -7;
  LF.speed = 28; RF.speed = 46; LM.connected = false;
  tick();
  assert(displays("Split Arcade") && displays("F/T: +10/  -7"));
  assert(displays("28/   46") && displays("L(14/13/12):101"));
  assert(displays("R(16/19/11):111"));
  assert(motor_logs.empty());
  LM.connected = true; LM.speed = -40; LM.amps = 2.5; LM.heat = 50;
  vex::now = 200; tick();
  assert(motor_logs.size() == 1);
  assert(motor_logs.back().find("DRV F=10 T=-7") != std::string::npos);
  assert(motor_logs.back().find("N=3/3") != std::string::npos);
  assert(motor_logs.back().find("L13=-40,2500,50") != std::string::npos);
  assert(motor_logs.back().find("R19=0,0,25") != std::string::npos);
  vex::now = 399; tick();
  assert(motor_logs.size() == 1); // Do not flood the controller's serial connection.
  vex::now = 400; tick();
  assert(motor_logs.size() == 2);
  // A recording being sent over USB owns the serial output: no debug lines may break up its lines.
  usb_send_running = true;
  vex::now = 600; tick();
  vex::now = 800; tick();
  assert(motor_logs.size() == 2);
  usb_send_running = false;
  vex::now = 1000; tick();
  assert(motor_logs.size() == 3);
  LM.speed = LM.amps = 0; LM.heat = 25;
  Controller.Axis3.reading = 0; Controller.Axis1.reading = 0;
  LF.speed = RF.speed = 0; LM.connected = true;
  tick();
  tap(brain_ui::next);
  assert(selection == 1);
  down(240, 210); // Home Calibrate overlaps Reset/Start: consume the entry tap.
  assert(selection == calibration_selection_start && displays("Tap Start"));
  assert(calibration_active.load());
  down(350, 210); // Sliding a held finger must not start a measurement.
  assert(displays("Tap Start"));
  release();
  tap(0, 0); // Outside all controls.
  tap(brain_ui::more_turns); tap(brain_ui::more_turns);
  assert(displays("Full turns: 3"));
  chassis.Gyro.reading = 123;
  down(350, 210);
  tick(); tick();
  assert(displays("Finish") && !displays("gyro_scale:"));
  release();
  assert(chassis.Gyro.reading == 123); // Calibration does not re-zero the sensor.
  tap(brain_ui::more_turns); // References are locked during recording.
  assert(displays("Full turns: 3"));
  chassis.Gyro.reading += 1086;
  tap(brain_ui::action);
  assert(displays("360.000 -> 362.000"));
  chassis.Gyro.reading += 10; tick();
  assert(displays("360.000 -> 362.000")); // Finished readings stay frozen.
  tap(brain_ui::action);
  assert(displays("360.000 -> 362.000")); // Done is not another start.
  tap(brain_ui::reset);
  for (int i = 0; i < 8; ++i) tap(brain_ui::more_turns);
  assert(displays("Full turns: 5"));
  for (int i = 0; i < 8; ++i) tap(brain_ui::fewer_turns);
  assert(displays("Full turns: 1"));

  // Reverse travel is valid, uses sensor deltas rather than total positions,
  // and never probes the uninstalled placeholder tracking wheel.
  tap(brain_ui::tabs[1]);
  assert(selection == calibration_selection_start + 1 && displays("Actual travel: 48.0"));
  chassis.left = 100; chassis.right = 200;
  tap(brain_ui::action);
  tap(brain_ui::distance_steps[3]);
  assert(displays("Actual travel: 48.0"));
  chassis.left -= 50; chassis.right -= 50;
  tap(brain_ui::action);
  assert(displays("Drive diameter: 3.1200"));
  assert(chassis.tracker_reads == 0);
  tap(brain_ui::distance_steps[1]);
  assert(displays("Actual travel: 47.9")); // Can enter measured fractional inches.
  assert(displays("Drive diameter: 3.1135"));
  tap(brain_ui::distance_steps[2]);
  assert(displays("Actual travel: 48.0"));
  tap(brain_ui::distance_steps[3]);
  assert(displays("Actual travel: 60.0"));
  tap(brain_ui::distance_steps[0]);
  assert(displays("Actual travel: 48.0"));

  // A missing configured tracker must not be read; one installed forward
  // tracker provides its own diameter, without replacing drive feedback.
  tap(brain_ui::reset);
  chassis.drive_setup = TANK_ONE_FORWARD_ROTATION;
  chassis.R_ForwardTracker.connected = false;
  tap(brain_ui::action);
  chassis.left += 50; chassis.right += 50;
  tap(brain_ui::action);
  assert(chassis.tracker_reads == 0);
  tap(brain_ui::reset);
  chassis.R_ForwardTracker.connected = true;
  chassis.tracker = 500;
  tap(brain_ui::action);
  chassis.left += 50; chassis.right += 50; chassis.tracker += 48;
  tap(brain_ui::action);
  assert(displays("Fwd diameter: 2.7500"));

  tap(brain_ui::reset);
  tap(brain_ui::action);
  const int tracker_reads = chassis.tracker_reads;
  chassis.R_ForwardTracker.connected = false;
  chassis.left += 50; chassis.right += 50;
  tap(brain_ui::action);
  assert(chassis.tracker_reads == tracker_reads);
  assert(displays("tracker unavailable"));
  tap(brain_ui::reset);
  for (int i = 0; i < 30; ++i) tap(brain_ui::distance_steps[3]);
  assert(displays("Actual travel: 240.0"));
  for (int i = 0; i < 30; ++i) tap(brain_ui::distance_steps[0]);
  assert(displays("Actual travel: 6.0"));
  tap(brain_ui::distance_steps[1]);
  assert(displays("Actual travel: 6.0"));

  // Reset and changing tabs both discard a running measurement.
  tap(brain_ui::action);
  tap(brain_ui::reset);
  assert(displays("Tap Start"));
  tap(brain_ui::action);
  tap(brain_ui::tabs[2]);
  assert(selection == calibration_selection_start + 2 && displays("Tap Start"));
  tap(brain_ui::action);
  vex::now += 5000;
  tap(brain_ui::action); // Drift must still run the full ten seconds.
  assert(displays("Measuring...") && !displays("Observed drift:"));
  vex::now += 5000; chassis.Gyro.reading += 0.1;
  tick();
  assert(displays("Observed drift: +0.600 deg/min"));

  tap(brain_ui::menu);
  assert(selection == 1 && displays("Override L")); // Restore prior auton.
  assert(!calibration_active.load());
  tap(brain_ui::calibrate);
  assert(selection == calibration_selection_start && displays("Tap Start"));
  tap(brain_ui::action);
  // Enabling competition discards the session without stopping motors or drawing.
  const int stops = chassis.stops, prior_lift_holds = lift_holds;
  const int frames = Brain.Screen.frames;
  disabled = false;
  tick();
  assert(!calibration_active.load());
  tap(brain_ui::tabs[1]);
  down(350, 210);
  assert(selection == calibration_selection_start && chassis.stops == stops && Brain.Screen.frames == frames);
  assert(lift_holds == prior_lift_holds);
  disabled = true;
  tick(); tick(); // A press held across re-enable/disable must not trigger Start.
  assert(displays("Tap Start"));
  assert(calibration_active.load());
  release();
  tap(brain_ui::action);
  assert(displays("Raw change:"));

  // Sensor loss or a startup timeout disables Start, but leaves navigation usable.
  chassis.Gyro.connected = false;
  tick();
  tap(brain_ui::action);
  assert(displays("IMU not ready") && displays("No IMU"));
  tap(brain_ui::tabs[1]);
  assert(selection == calibration_selection_start + 1);
  chassis.Gyro.connected = true; imu_ready = false;
  tap(brain_ui::action);
  assert(displays("IMU not ready"));
  imu_ready = true; tick();
  assert(displays("Tap Start"));
  tap(brain_ui::menu);
  assert(selection == 1);

  // Grab's X button must not change routes or enter calibration while driving.
  for (int i = 0; i < 12; ++i) press(Controller.ButtonX);
  press(Controller.ButtonY);
  assert(selection == 1 && !calibration_active.load());
  Controller.ButtonX.value = true; tick();
  motors_on = false; tick();
  assert(selection == 1); // Holding X through disable must not navigate either.
  Controller.ButtonX.value = false; tick();

  // Disabled route-selection shortcuts remain optional and edge-triggered.
  press(Controller.ButtonX);
  assert(selection == 2);
  press(Controller.ButtonY);
  assert(selection == 1);
  Controller.ButtonX.value = true; tick(); tick();
  assert(selection == 2);
  Controller.ButtonX.value = false; tick();
  tap(brain_ui::previous); tap(brain_ui::previous);
  assert(selection == 0);
  tap(brain_ui::previous);
  assert(selection == calibration_selection_start - 1);
  tap(brain_ui::next);
  assert(selection == 0);

  // Standalone driver commands must finish before Start becomes available.
  motors_on = true;
  calibration_driver_running = true;
  calibration_driver_paused = false;
  const int stops_before_pause = chassis.stops, holds_before_pause = lift_holds;
  tap(brain_ui::calibrate);
  assert(calibration_active.load() && displays("Pausing driver control"));
  assert(chassis.stops == stops_before_pause);
  tap(brain_ui::action);
  assert(!displays("Raw change:"));
  calibration_driver_paused = true;
  tap(brain_ui::action); // Discard the tap that arrives with the acknowledgement.
  assert(displays("Tap Start"));
  assert(chassis.stops == stops_before_pause + 1);
  assert(lift_holds == holds_before_pause + 1); // The DR4B holds instead of dropping.
  tap(brain_ui::action);
  assert(displays("Raw change:"));
  tap(brain_ui::menu);
  assert(!calibration_active.load());

  // DR4B lift page: opens from the menu, waits for the driver loop to pause, moves the lift
  // only while Up/Down is held, and hands the lift back on Menu.
  const int auton_before_lift = selection;
  const auto center = [](const brain_ui::Rect& r) { return std::make_pair(r.x + r.width / 2, r.y + r.height / 2); };
  const auto up = center(brain_ui::lift_up), dn = center(brain_ui::lift_down);
  calibration_driver_running = true;
  calibration_driver_paused = false;
  tap(brain_ui::lift_open);
  assert(selection == lift_page_selection && calibration_active.load());
  assert(displays("Pausing driver control") && displays("Port 1:") && displays("top: 95"));
  assert(displays("Port 10 only")); // Tabs and rows are labelled by the wired port.
  down(up.first, up.second); release();
  assert(bench_calls == 0); // No lift command until the driver loop has paused.
  calibration_driver_paused = true;
  tick();
  assert(bench_calls > 0 && bench_which == 0 && !bench_up && !bench_down);
  down(up.first, up.second);
  assert(bench_up && !bench_down);
  tick();
  assert(bench_up); // Still held.
  down(up.first, 20); // Touch position jitters while held: keep going.
  assert(bench_up);
  release(); // Lifting the finger stops.
  assert(!bench_up);
  down(400, 120); down(up.first, up.second); // A press that starts elsewhere does not move it.
  assert(!bench_up);
  release();
  press(Controller.ButtonX); // Controller shortcuts cannot leave the page.
  assert(selection == lift_page_selection);
  tap(brain_ui::tabs[2]);
  assert(bench_which == 2 && displays("Other motor released"));
  down(dn.first, dn.second);
  assert(bench_down && !bench_up && bench_which == 2);
  release();
  assert(!bench_down);
  m13_plugged = false; tick();
  assert(displays("Port 10: not plugged in"));
  down(up.first, up.second);
  assert(!bench_up); // Selected motor unplugged: Up does nothing.
  release();
  m13_plugged = true;
  motors_on = false; tick();
  assert(displays("Disabled? Motors may not respond"));
  down(up.first, up.second);
  assert(bench_up); // Only a warning: the command is still sent.
  release();
  motors_on = true;
  const int holds_before_menu = lift_holds;
  tap(brain_ui::menu);
  assert(selection == auton_before_lift && !calibration_active.load());
  assert(lift_holds == holds_before_menu + 1); // The lift holds its height when the page closes.
  // An enabled match closes the page without touching the motors.
  tap(brain_ui::lift_open);
  assert(selection == lift_page_selection && calibration_active.load());
  const int holds_before_match = lift_holds, bench_before_match = bench_calls;
  disabled = false; tick();
  assert(!calibration_active.load() && lift_holds == holds_before_match && bench_calls == bench_before_match);
  disabled = true; tick();
  assert(calibration_active.load() && displays("Port 1:")); // The page reopens fresh afterwards.
  tap(brain_ui::menu);
  assert(!calibration_active.load() && selection == auton_before_lift);

  // Odom waits for driver control to release the chassis and takes a local origin.
  chassis.drive_setup = TANK_ONE_SIDEWAYS_ROTATION;
  chassis.Gyro.reading = 173;
  chassis.sideways = 30;
  const int auton_before_odom = selection;
  const int stops_before_odom = chassis.stops;
  tap(brain_ui::odom_open);
  assert(selection == odom_page_selection && displays("Odom Test"));
  assert(displays("Pausing driver control") && calibration_active.load());
  assert(chassis.stops == stops_before_odom);
  calibration_driver_paused = true;
  tick();
  assert(displays("Ready to hand-push") && displays("0.0 deg"));
  assert(chassis.stops == stops_before_odom); // The driver already released its brake.
  const auto arrow = [] {
    const auto& strokes = Brain.Screen.strokes;
    return strokes.at(strokes.size() - 3);
  };
  const auto initial_arrow = arrow();
  assert(initial_arrow.x1 == initial_arrow.x2 && initial_arrow.y2 < initial_arrow.y1);

  chassis.sideways += 4;
  tick();
  assert(displays("+4.00 in"));
  assert(std::count(Brain.Screen.lines.begin(), Brain.Screen.lines.end(), "4.00 in") == 1);
  assert(arrow().x1 > initial_arrow.x1 && arrow().y1 == initial_arrow.y1);
  tap(brain_ui::action);
  assert(arrow().x1 == initial_arrow.x1);
  assert(chassis.Gyro.reading == 173); // The page only changes its displayed reference.

  // A full in-place turn at the configured 7.5-inch offset stays at the origin.
  for (int quarter = 1; quarter <= 4; ++quarter) {
    chassis.Gyro.reading += 90;
    chassis.sideways -= 7.5 * to_rad(90);
    chassis.left += 8;
    chassis.right -= 8;
    tick();
    assert(std::count(Brain.Screen.lines.begin(), Brain.Screen.lines.end(), "0.00 in") == 1);
    if (quarter == 1) {
      assert(displays("90.0 deg"));
      assert(arrow().x2 > arrow().x1 && arrow().y2 == arrow().y1);
    }
  }
  assert(displays("0.0 deg") && arrow().x2 == initial_arrow.x2 && arrow().y2 == initial_arrow.y2);
  chassis.R_SidewaysTracker.connected = false;
  tick();
  assert(displays("Side wheel missing"));
  chassis.R_SidewaysTracker.connected = true;
  chassis.Gyro.connected = false;
  tick();
  assert(displays("IMU not ready") && displays("--"));
  chassis.Gyro.connected = true;
  chassis.Gyro.reading = std::numeric_limits<double>::quiet_NaN();
  tick();
  assert(displays("Waiting for sensors"));
  chassis.Gyro.reading = 180;
  tap(brain_ui::menu);
  assert(selection == auton_before_odom && !calibration_active.load());

  calibration_driver_running = false;
  motors_on = false;
  tap(brain_ui::odom_open);
  assert(displays("Ready to hand-push") && chassis.last_stop == vex::coast);
  assert(chassis.stops == stops_before_odom + 1);
  const int frames_before_match = Brain.Screen.frames;
  disabled = false;
  tick();
  assert(!calibration_active.load() && Brain.Screen.frames == frames_before_match);
  assert(chassis.stops == stops_before_odom + 1);
  disabled = true;
  tick();
  assert(selection == odom_page_selection && displays("0.0 deg"));
  tap(brain_ui::menu);
  assert(selection == auton_before_odom && !calibration_active.load());
  std::puts("PASS: Brain menu, calibration, lift, and odometry test page");
}
''')
    subprocess.run([
        os.environ.get("CXX", "clang++"), "-std=c++11", "-Wall", "-Wextra",
        "-I" + str(tmp), "-I" + str(ROOT / "include"), str(tmp / "check.cpp"),
        str(ROOT / "src/calibration.cpp"), str(ROOT / "src/brain_menu.cpp"),
        str(ROOT / "src/brain_ui.cpp"), str(ROOT / "src/lift_page.cpp"),
        str(ROOT / "src/odom_page.cpp"), str(ROOT / "src/JAR-Template/odom.cpp"),
        str(ROOT / "src/JAR-Template/util.cpp"),
        "-o", str(tmp / "check"),
    ], check=True)
    subprocess.run([str(tmp / "check")], check=True)
