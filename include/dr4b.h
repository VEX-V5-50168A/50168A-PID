#pragma once

// DR4B lift driven by two motors (dr4b_motors) through 16T -> 60T gears.
// Angles are degrees the bar (60T gear) turns, counted from the bottom (0).
struct Dr4bSettings {
  double up_speed;      // Percent velocity while raising.
  double down_speed;    // Percent velocity while lowering (enter a positive number).
  double top_deg;       // Top angle for slowdown, alerts, and automatic or bench stops. 0 disables it.
  double slow_speed;    // Percent velocity near the top and bottom, so the lift stops accurately.
  double slow_zone_deg; // How close to the top or bottom the slow speed starts.
};

extern const Dr4bSettings dr4b_settings; // Edit the values in src/robot-config.cpp.
extern const double dr4b_gear_ratio;     // Motor degrees per bar degree (60T / 16T), in src/robot-config.cpp.

// Double-click timing: a tap of at most this long, then the next press within this long after release.
// 400 ms leaves room for the shoulder buttons and radio delay; 300 ms missed real double-clicks.
const double dr4b_double_click_ms =240;

// Finding the bottom: while lowering, the lift may go past 0 (by at most dr4b_seek_deg) until it sits
// on its bottom stop. Motors slower than dr4b_stall_pct for dr4b_stall_ms mean it is on the stop,
// and that spot becomes the new 0, so overshoot and slipping do not add up over a match.
const double dr4b_seek_deg = 25;
const double dr4b_stall_pct = 3;
const double dr4b_stall_ms = 150;

// Resting on the bottom: at or below this angle the stop carries the lift, so the motors let go
// (coast) instead of holding. Holding there keeps pressing into the stop and heats the motors.
const double dr4b_rest_deg = 3;

// Jam guard: raising for dr4b_jam_ms while the motors turn slower than dr4b_stall_pct means the lift
// is on its mechanical top or stuck. It then stops pushing until R1 is released, instead of stalling
// at full current (which overheats the motors within a minute or two).
const double dr4b_jam_ms = 500;

// Driver logic without hardware, so tests can check it on a computer.
// Returns percent velocity: positive raises, negative lowers, 0 holds the current height.
inline double dr4b_driver_speed(bool up, bool down, double angle_deg, const Dr4bSettings& s,
                                bool stop_at_top = true) {
  if (up == down) return 0; // Neither or both buttons: hold.
  const double slow = s.slow_speed;
  if (up) {
    if (s.top_deg <= 0) return s.up_speed; // No top limit yet.
    if (stop_at_top && angle_deg >= s.top_deg) return 0;
    return angle_deg >= s.top_deg - s.slow_zone_deg && slow < s.up_speed ? slow : s.up_speed;
  }
  if (angle_deg <= -dr4b_seek_deg) return 0; // Never found the stop: something is wrong, so hold.
  return -(angle_deg <= s.slow_zone_deg && slow < s.down_speed ? slow : s.down_speed);
}

// Returns true once the lift has been sitting on its bottom stop for dr4b_stall_ms:
// lowering is commanded near the bottom, but the motors have (almost) stopped turning.
struct Dr4bBottomFinder {
  double still_since_ms = -1;
  bool update(bool lowering, double angle_deg, double speed_pct, double now_ms, const Dr4bSettings& s) {
    if (!lowering || angle_deg > s.slow_zone_deg || speed_pct > dr4b_stall_pct ||
        speed_pct < -dr4b_stall_pct) {
      still_since_ms = -1;
      return false;
    }
    if (still_since_ms < 0) still_since_ms = now_ms;
    return now_ms - still_since_ms >= dr4b_stall_ms;
  }
};

// Returns true once raising has been commanded for dr4b_jam_ms while the motors (almost) stand still
// or even slide down: pushing on would only heat the motors.
struct Dr4bJamGuard {
  double slow_since_ms = -1;
  bool update(bool raising, double speed_pct, double now_ms) {
    if (!raising || speed_pct > dr4b_stall_pct) {
      slow_since_ms = -1;
      return false;
    }
    if (slow_since_ms < 0) slow_since_ms = now_ms;
    return now_ms - slow_since_ms >= dr4b_jam_ms;
  }
};

// Keeps an auton target between the bottom (0) and the top limit.
inline double dr4b_clamp_target(double angle_deg, const Dr4bSettings& s) {
  if (s.top_deg > 0 && angle_deg > s.top_deg) angle_deg = s.top_deg;
  return angle_deg < 0 ? 0 : angle_deg;
}

// Watches one button for presses and double-clicks.
struct Dr4bClick {
  enum Event { none, press, double_click };
  bool last = false;
  bool tapped = false;   // The last press was a short tap that can start a double-click.
  bool second = false;   // The current press already completed a double-click.
  double pressed_ms = 0, released_ms = 0;

  Event update(bool pressing, double now_ms) {
    Event event = none;
    if (pressing && !last) {
      const double gap = now_ms - released_ms;
      second = tapped && gap >= 0 && gap <= dr4b_double_click_ms;
      event = second ? double_click : press;
      tapped = false;
      pressed_ms = now_ms;
    } else if (!pressing && last) {
      // A third quick press does not count as another double-click.
      tapped = !second && now_ms - pressed_ms <= dr4b_double_click_ms;
      released_ms = now_ms;
    }
    last = pressing;
    return event;
  }
};

// Turns R1/L1 into lift commands: hold to move by hand, double-click to go all the way.
// An automatic move keeps going after release; any new press of R1 or L1 cancels it.
struct Dr4bButtons {
  enum Command { manual, start_top, start_bottom, automatic };
  Dr4bClick up_click, down_click;
  bool auto_move = false;

  Command update(bool up, bool down, double now_ms, const Dr4bSettings& s) {
    const Dr4bClick::Event u = up_click.update(up, now_ms);
    const Dr4bClick::Event d = down_click.update(down, now_ms);
    // Going to the top needs a measured top limit; otherwise R1 stays a normal press.
    if (u == Dr4bClick::double_click && !down && s.top_deg > 0) {
      auto_move = true;
      return start_top;
    }
    if (d == Dr4bClick::double_click && !up) {
      auto_move = true;
      return start_bottom;
    }
    if (u != Dr4bClick::none || d != Dr4bClick::none) auto_move = false;
    return auto_move ? automatic : manual;
  }
};

// Returns true once when the lift reaches the top limit (used to buzz the controller).
// It counts as arrived within arrive_deg of the top, so an automatic move that stops a
// degree short still buzzes. It only re-arms after the lift drops rearm_deg below the top,
// so small wobbles at the top do not buzz again. Never fires while the top limit is off (0).
struct Dr4bTopAlert {
  bool armed = true;
  bool update(double angle_deg, const Dr4bSettings& s, double arrive_deg = 2, double rearm_deg = 10) {
    if (s.top_deg <= 0) return false;
    if (angle_deg >= s.top_deg - arrive_deg) {
      const bool fire = armed;
      armed = false;
      return fire;
    }
    if (angle_deg < s.top_deg - rearm_deg) armed = true;
    return false;
  }
};

void dr4b_init();                     // Call once at startup with the lift fully down.
void dr4b_driver(bool up, bool down, double vision_pct = 0); // Call every driver loop: up = R1, down = L1.
void dr4b_hold();                     // Stop the lift: brake mid-air, coast on the bottom stop (also cancels an automatic move).
double dr4b_angle();                  // Current bar angle in degrees.
double dr4b_temperature();            // Hotter lift motor in deg C. V5 motors cut power from about 55 C.

// Brain lift page: move the lift at slow_speed within the usual limits. which: 0 = both motors,
// 1 = rotation_bar (PORT12) only, 2 = rotation_bar2 (PORT13) only. With one motor selected the
// other coasts, so the two never fight. Call every tick while the page owns the lift.
void dr4b_bench(int which, bool up, bool down);
bool dr4b_motor_installed(int which); // which: 1 or 2.
int dr4b_motor_port(int which);       // Port number printed on the Brain (1-21) of that motor.
double dr4b_motor_angle(int which);   // Bar degrees measured by that motor alone (which: 1 or 2).

// Auton: move to an angle (kept within the limits) and hold there.
// wait = true returns once the lift arrives, or after 3 seconds if it is stuck.
void dr4b_move_to(double angle_deg, double speed_pct = 100, bool wait = true);

// Wait for a previously started move without issuing a new motor command.
// Returns false and holds the lift on timeout. Targets use bar degrees.
bool dr4b_wait_for(double angle_deg, double timeout_ms = 3000);
