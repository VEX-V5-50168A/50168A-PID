#include "vex.h"
#include "brain_menu.h"
#include "brain_ui.h"
#include "calibration.h"
#include "lift_page.h"

namespace {
const char* const auton_names[] = {
    "Override (empty)", "HS L left AWP", "HS L right AWP",
    "HS R left AWP", "HS R right AWP", "HS Skills", "HS red AWP"
};
static_assert(sizeof(auton_names) / sizeof(auton_names[0]) == calibration_selection_start,
              "Calibration must follow the auton entries");

struct MenuState {
  bool initialized = false;
  bool touch = false, next = false, previous = false, select = false;
  int last_auton = 0;
};
MenuState state;

void draw_menu(int selection, bool imu_ready) {
  brain_ui::begin_frame();
  Brain.Screen.printAt(10, 28, "50168A / Auton selection");
  Brain.Screen.printAt(10, 62, "%d / %d  %s", selection + 1,
                       calibration_selection_start, auton_names[selection]);
  Brain.Screen.printAt(10, 94, true, "IMU: %s", imu_ready ? "ready" : "not ready");
  Brain.Screen.printAt(10, 122, "Heading: %.1f deg", chassis.get_absolute_heading());
  Brain.Screen.printAt(10, 164, "Tap Calibrate to pause and set up");
  brain_ui::button(brain_ui::previous, "< Prev");
  brain_ui::button(brain_ui::calibrate, "Calibrate", true, true);
  brain_ui::button(brain_ui::next, "Next >");
  brain_ui::button(brain_ui::lift_open, "DR4B Lift");
  Brain.Screen.render();
}
} // namespace

int brain_menu_tick(int selection, bool allowed, bool imu_ready, bool motors_enabled) {
  const bool touching = Brain.Screen.pressing();
  const bool next = Controller.ButtonX.pressing();
  const bool previous = Controller.ButtonY.pressing();
  const bool select = limit_switch.pressing();
  brain_ui::Touch touch(allowed && state.initialized && touching && !state.touch,
                        Brain.Screen.xPosition(), Brain.Screen.yPosition());
  const bool next_edge = state.initialized &&
      ((next && !state.next) || (select && !state.select));
  const bool previous_edge = state.initialized && previous && !state.previous;
  state.initialized = true;
  state.touch = touching;
  state.next = next;
  state.previous = previous;
  state.select = select;

  if (!allowed) {
    calibration_tick(-1, false, imu_ready);
    lift_page_tick(false, motors_enabled, {}, false, -1, -1);
    return selection;
  }
  if (selection == lift_page_selection) {
    // Touch-only page: controller and switch shortcuts are ignored while it owns the lift.
    if (lift_page_tick(true, motors_enabled, touch, touching,
                       Brain.Screen.xPosition(), Brain.Screen.yPosition())) {
      return selection;
    }
    selection = state.last_auton;
    draw_menu(selection, imu_ready);
    return selection;
  }

  if (selection < calibration_selection_start) state.last_auton = selection;
  // Keep the existing optional controller/switch shortcuts for menu selection.
  if (next_edge != previous_edge) {
    const int count = calibration_selection_start + 3;
    selection = (selection + (next_edge ? 1 : count - 1)) % count;
    touch = {}; // A navigation press cannot also operate the newly opened page.
  }

  if (selection < calibration_selection_start) {
    if (touch.hits(brain_ui::calibrate)) {
      selection = calibration_selection_start;
      touch = {};
    } else if (touch.hits(brain_ui::lift_open)) {
      // The calibration session is already closed on the menu, so the lift page can take over.
      selection = lift_page_selection;
      lift_page_tick(true, motors_enabled, {}, touching,
                     Brain.Screen.xPosition(), Brain.Screen.yPosition());
      return selection;
    } else if (touch.hits(brain_ui::previous)) {
      selection = (selection + calibration_selection_start - 1) % calibration_selection_start;
    } else if (touch.hits(brain_ui::next)) {
      selection = (selection + 1) % calibration_selection_start;
    }
  }

  if (selection >= calibration_selection_start) {
    const int mode = calibration_tick(selection - calibration_selection_start, true, imu_ready, touch);
    selection = mode < 0 ? state.last_auton : calibration_selection_start + mode;
  } else {
    calibration_tick(-1, true, imu_ready);
  }
  if (selection < calibration_selection_start) {
    state.last_auton = selection;
    draw_menu(selection, imu_ready);
  }
  return selection;
}
