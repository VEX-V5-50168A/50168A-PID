#include "vex.h"
#include "calibration.h"
#include "dr4b.h"
#include "lift_page.h"

namespace {
enum Held { none, up, down };

struct Page {
  bool open = false;
  bool ready = false; // Driver control has paused, so this page owns the lift.
  int which = 0;      // 0 = both motors, 1 = rotation_bar only, 2 = rotation_bar2 only.
  Held held = none;
};
Page page;


void close(bool hold_lift) {
  if (page.open && page.ready && hold_lift) dr4b_hold();
  page = Page();
  calibration_active = false; // Driver control resumes.
}

// Motors are labelled by the port number on the Brain, so the page matches the wiring.
void print_motor(int y, int which) {
  const int port = dr4b_motor_port(which);
  if (dr4b_motor_installed(which)) {
    Brain.Screen.printAt(10, y, "Port %d: %7.1f deg", port, dr4b_motor_angle(which));
  } else {
    Brain.Screen.printAt(10, y, "Port %d: not plugged in", port);
  }
}

void draw(bool motors_enabled, bool can_move) {
  brain_ui::begin_frame();
  char labels[3][16] = {"Both"};
  for (int i = 1; i < 3; ++i) snprintf(labels[i], sizeof(labels[i]), "Port %d only", dr4b_motor_port(i));
  for (int i = 0; i < 3; ++i) brain_ui::button(brain_ui::tabs[i], labels[i], true, page.which == i);
  print_motor(76, 1);
  print_motor(104, 2);
  if (dr4b_settings.top_deg > 0) {
    Brain.Screen.printAt(10, 132, "Bar avg: %6.1f deg  top: %.0f", dr4b_angle(), dr4b_settings.top_deg);
  } else {
    Brain.Screen.printAt(10, 132, "Bar avg: %6.1f deg  top: not set", dr4b_angle());
  }
  // A warning only: if the robot really is disabled the motors ignore commands anyway.
  const char* status = !motors_enabled ? "Disabled? Motors may not respond" :
                       !page.ready ? "Pausing driver control..." :
                       page.which != 0 ? "Other motor released (coast)" :
                       "Hold Up/Down: slow speed, limits on";
  Brain.Screen.printAt(10, 164, false, "%s", status);
  brain_ui::button(brain_ui::menu, "Menu");
  brain_ui::button(brain_ui::lift_down, "Down", can_move, page.held == down);
  brain_ui::button(brain_ui::lift_up, "Up", can_move, page.held == up);
  Brain.Screen.render();
}
} // namespace

bool lift_page_tick(bool allowed, bool motors_enabled, brain_ui::Touch fresh,
                    bool touching, int x, int y) {
  if (!allowed) {
    if (page.open) close(false); // An enabled match owns the motors: leave them alone.
    return false;
  }
  if (!page.open) {
    page.open = true;
    calibration_active = true; // Ask the driver loop to pause, the same way calibration does.
    fresh = {};                // The tap that opened the page cannot also press a button.
  }
  if (fresh.hits(brain_ui::menu)) {
    close(true);
    return false;
  }
  for (int i = 0; i < 3; ++i) {
    if (fresh.hits(brain_ui::tabs[i])) {
      page.which = i;
      page.held = none;
    }
  }
  if (!page.ready && (!calibration_driver_running.load() || calibration_driver_paused.load())) {
    page.ready = true;
    fresh = {}; // A tap made while waiting cannot start a move.
  }

  const int which = page.which;
  const bool plugged_in = which == 0 ? dr4b_motor_installed(1) || dr4b_motor_installed(2)
                                     : dr4b_motor_installed(which);
  const bool can_move = page.ready && plugged_in;
  // A move must start with a fresh tap on Up/Down and keeps going until the finger lifts.
  // The finger position is not re-checked while held: it can jitter on the touchscreen.
  if (fresh.hits(brain_ui::lift_up)) page.held = up;
  else if (fresh.hits(brain_ui::lift_down)) page.held = down;
  (void)x;
  (void)y;
  if (!can_move || !touching) page.held = none;
  if (page.ready) dr4b_bench(which, page.held == up, page.held == down);
  draw(motors_enabled, can_move);
  return true;
}
