#include "vex.h"
#include <cmath>

using namespace vex;

namespace {
// Valve state that opens the clamp when double-click L1 starts lowering the lift.
constexpr bool bottom_shortcut_grab_open = false;

// True after a move command. The next idle loop latches the hold once, at the
// height where the lift stopped, instead of re-latching it every loop.
bool moving = false;
Dr4bButtons buttons;            // R1/L1 press and double-click tracking.
Dr4bBottomFinder bottom_finder; // Notices when the lift sits on its bottom stop.
bool seeking_top = false;       // Double-click R1: raising on its own until the top limit.
bool seeking_bottom = false;    // Double-click L1: lowering on its own until the stop is found.
double seek_started_ms = 0;
bool seated = false;            // Already found the stop during this lowering: hold, do not push.
Dr4bJamGuard jam_guard;         // Notices when raising pushes against the top or a jam.
bool jammed = false;            // Jammed during this press of R1: hold, do not push.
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
  dr4b_motors.setStopping(hold); // Only auton moves (dr4b_move_to) end in hold; see dr4b_hold().
  dr4b_motors.setTimeout(3, sec); // A jammed lift cannot freeze a waiting dr4b_move_to().
  dr4b_motors.setPosition(0, deg);
  dr4b_hold();
}

double dr4b_angle() {
  // The motors turn dr4b_gear_ratio times as far as the bar.
  return average(rotation_bar.position(deg), rotation_bar2.position(deg)) / dr4b_gear_ratio;
}

double dr4b_temperature() {
  const bool a = rotation_bar.installed(), b = rotation_bar2.installed();
  const double t1 = a ? rotation_bar.temperature(temperatureUnits::celsius) : 0;
  const double t2 = b ? rotation_bar2.temperature(temperatureUnits::celsius) : 0;
  return t1 > t2 ? t1 : t2;
}

void dr4b_hold() {
  // Mid-air the motors brake: unlike hold they draw no current, so they cannot overheat while the
  // lift waits, but a heavy lift may sag slowly (rubber bands fix that). On the bottom stop they coast.
  dr4b_motors.stop(dr4b_angle() <= dr4b_rest_deg ? coast : brake);
  moving = false;
  seeking_top = false;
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
    dr4b_hold(); // A new choice starts from both motors braking...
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
    else if (moving) dr4b_motors.stop(brake);
  } else {
    motor& selected = which == 1 ? rotation_bar : rotation_bar2;
    if (speed != 0) selected.spin(forward, speed, velocityUnits::pct);
    else if (moving) selected.stop(brake);
  }
  moving = speed != 0;
}

void dr4b_driver(bool up, bool down, double vision_pct) {
  // timer::system() counts from program start, so presses from an earlier driver period still line up.
  const double now = timer::system();
  const Dr4bButtons::Command command = buttons.update(up, down, now, dr4b_settings);
  switch (command) {
    // The automatic trips slow near the ends and hold at the configured top or the bottom stop.
    case Dr4bButtons::start_top:
    case Dr4bButtons::start_bottom:
      seeking_top = command == Dr4bButtons::start_top;
      seeking_bottom = !seeking_top;
      if (seeking_bottom) {
        // Set once when the shortcut starts, not on every lowering tick.
        Grab.set(bottom_shortcut_grab_open);
      }
      seek_started_ms = now;
      break;
    case Dr4bButtons::automatic:
      break;
    case Dr4bButtons::manual:
      seeking_top = false;
      seeking_bottom = false;
      break;
  }
  const bool seeking = seeking_top || seeking_bottom;
  if (seeking && now - seek_started_ms > 3000) {
    dr4b_hold(); // A jammed lift gives up after 3 s instead of pushing forever.
    return;
  }
  if (seeking) {
    up = seeking_top;
    down = seeking_bottom;
  }
  const bool vision = !seeking && !up && !down && vision_pct != 0;
  if (vision) {
    up = vision_pct > 0;
    down = vision_pct < 0;
  }
  if (!down) seated = false; // Lowering stopped: look for the stop again next time.
  if (seated) down = false;  // Still holding L1 on the stop: hold instead of pushing.
  if (!up) jammed = false;   // R1 released: the next press may try again.
  if (jammed) up = false;    // Still holding R1 after a jam: hold instead of pushing.

  const double angle = dr4b_angle();
  const bool stop_at_top = seeking || vision; // A held R1 can continue past the configured top.
  double speed = dr4b_driver_speed(up, down, angle, dr4b_settings, stop_at_top);
  if (vision && std::fabs(speed) > std::fabs(vision_pct)) speed = vision_pct;
  if (bottom_finder.update(speed < 0, angle, dr4b_speed_pct(), now, dr4b_settings)) {
    dr4b_motors.setPosition(0, deg); // The lift is on its bottom stop: this is the true 0.
    seated = true;
    dr4b_hold();
    return;
  }
  if (jam_guard.update(speed > 0, dr4b_speed_pct(), now)) {
    jammed = true; // On the mechanical top or stuck: stop pushing at full current.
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

bool dr4b_wait_for(double angle_deg, double timeout_ms) {
  if ((!rotation_bar.installed() && !rotation_bar2.installed()) || !std::isfinite(angle_deg) ||
      !std::isfinite(timeout_ms) || timeout_ms <= 0) {
    dr4b_hold();
    return false;
  }
  const double target = dr4b_clamp_target(angle_deg, dr4b_settings);
  timer elapsed;
  double settled_ms = 0;
  while (elapsed.time(msec) < timeout_ms) {
    if (fabs(dr4b_angle() - target) <= 2) settled_ms += 10;
    else settled_ms = 0;
    if (settled_ms >= 50) return true;
    wait(10, msec);
  }
  dr4b_hold();
  return false;
}
