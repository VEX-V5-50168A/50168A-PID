#include "vex.h"

using namespace vex;

namespace {
// True after a move command. The next idle loop latches the hold once, at the
// height where the lift stopped, instead of re-latching it every loop.
bool moving = false;
Dr4bButtons buttons;            // R1/L1 press and double-click tracking.
Dr4bBottomFinder bottom_finder; // Notices when the lift sits on its bottom stop.
bool seeking_bottom = false;    // Double-click L1: lowering on its own until the stop is found.
double seek_started_ms = 0;
bool seated = false;            // Already found the stop during this lowering: hold, do not push.
int bench_which = -1;           // Motor choice of the Brain lift page; -1 = page not driving.

// Averages the motors that are plugged in, so readings still work if one cable comes loose.
double average(double first, double second) {
  const bool a = rotation_bar.installed(), b = rotation_bar2.installed();
  if (a && b) return (first + second) / 2;
  return a ? first : b ? second : 0;
}

double dr4b_speed_pct() {
  return average(rotation_bar.velocity(pct), rotation_bar2.velocity(pct));
}
} // namespace

void dr4b_init() {
  dr4b_motors.setStopping(hold);
  dr4b_motors.setTimeout(3, sec); // A jammed lift cannot freeze a waiting dr4b_move_to().
  dr4b_motors.setPosition(0, deg);
  dr4b_hold();
}

double dr4b_angle() {
  // The motors turn dr4b_gear_ratio times as far as the bar.
  return average(rotation_bar.position(deg), rotation_bar2.position(deg)) / dr4b_gear_ratio;
}

void dr4b_hold() {
  dr4b_motors.stop(hold);
  moving = false;
  seeking_bottom = false;
  buttons.auto_move = false;
  bench_which = -1;
}

bool dr4b_motor_installed(int which) {
  return (which == 1 ? rotation_bar : rotation_bar2).installed();
}

int dr4b_motor_port(int which) {
  return (which == 1 ? rotation_bar : rotation_bar2).index() - PORT1 + 1;
}

double dr4b_motor_angle(int which) {
  return (which == 1 ? rotation_bar : rotation_bar2).position(deg) / dr4b_gear_ratio;
}

void dr4b_bench(int which, bool up, bool down) {
  if (which != bench_which) {
    dr4b_hold(); // A new choice starts from both motors holding...
    if (which == 1) rotation_bar2.stop(coast); // ...then releases the motor that is not selected.
    if (which == 2) rotation_bar.stop(coast);
    bench_which = which;
  }
  const Dr4bSettings& s = dr4b_settings;
  const Dr4bSettings slow = {s.slow_speed, s.slow_speed, s.top_deg, s.slow_speed, s.slow_zone_deg};
  const double angle = which == 0 ? dr4b_angle() : dr4b_motor_angle(which);
  const double speed = dr4b_driver_speed(up, down, angle, slow);
  if (which == 0) {
    if (speed != 0) dr4b_motors.spin(forward, speed, velocityUnits::pct);
    else if (moving) dr4b_motors.stop(hold);
  } else {
    motor& selected = which == 1 ? rotation_bar : rotation_bar2;
    if (speed != 0) selected.spin(forward, speed, velocityUnits::pct);
    else if (moving) selected.stop(hold);
  }
  moving = speed != 0;
}

void dr4b_driver(bool up, bool down) {
  // timer::system() counts from program start, so presses from an earlier driver period still line up.
  const double now = timer::system();
  switch (buttons.update(up, down, now, dr4b_settings)) {
    case Dr4bButtons::start_top:
      seeking_bottom = false;
      dr4b_move_to(dr4b_settings.top_deg, dr4b_settings.up_speed, false);
      return;
    case Dr4bButtons::start_bottom:
      seeking_bottom = true;
      seek_started_ms = now;
      break;
    case Dr4bButtons::automatic:
      if (!seeking_bottom) return; // Going to the top: the motors finish on their own, then hold.
      break;
    case Dr4bButtons::manual:
      seeking_bottom = false;
      break;
  }
  if (seeking_bottom && now - seek_started_ms > 3000) {
    dr4b_hold(); // Same 3 s limit as the trip to the top, in case the lift is jammed.
    return;
  }
  if (seeking_bottom) {
    up = false;
    down = true;
  }
  if (!down) seated = false; // Lowering stopped: look for the stop again next time.
  if (seated) down = false;  // Still holding L1 on the stop: hold instead of pushing.

  const double angle = dr4b_angle();
  const double speed = dr4b_driver_speed(up, down, angle, dr4b_settings);
  if (bottom_finder.update(speed < 0, angle, dr4b_speed_pct(), now, dr4b_settings)) {
    dr4b_motors.setPosition(0, deg); // The lift is on its bottom stop: this is the true 0.
    seated = true;
    dr4b_hold();
    return;
  }
  if (speed != 0) {
    dr4b_motors.spin(forward, speed, velocityUnits::pct);
    moving = true;
  } else if (moving) {
    dr4b_hold();
  }
}

void dr4b_move_to(double angle_deg, double speed_pct, bool wait) {
  moving = true; // Driver control re-latches the hold if it takes over mid-move.
  const double motor_deg = dr4b_clamp_target(angle_deg, dr4b_settings) * dr4b_gear_ratio;
  dr4b_motors.spinToPosition(motor_deg, deg, speed_pct, velocityUnits::pct, wait);
}
