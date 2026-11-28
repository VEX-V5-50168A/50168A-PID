#include "vex.h"
#include "brain_menu.h"
#include "brain_ui.h"
#include "calibration.h"
#include "lift_page.h"
#include "recorder.h"
#include "anti_tip.h"
#include "anti_tip_config.h"

namespace {
constexpr brain_ui::Rect assist_button{336, 4, 136, 40};
const char* const auton_names[] = {
    "Override R", "Override L", "Override R RED", "Override L RED"
};
static_assert(sizeof(auton_names) / sizeof(auton_names[0]) == calibration_selection_start,
              "Calibration must follow the auton entries");

struct MenuState {
  bool initialized = false;
  bool touch = false, next = false, previous = false;
  int last_auton = 0;
  vex::timer motor_log_timer;
};
MenuState state;

void draw_menu(int selection, bool imu_ready) {
  brain_ui::begin_frame();
  Brain.Screen.printAt(10, 28, "50168A / Split Arcade");
  Brain.Screen.printAt(10, 62, "%d / %d  %s", selection + 1,
                       calibration_selection_start, auton_names[selection]);
  Brain.Screen.printAt(10, 94, true, "IMU: %s", imu_ready ? "ready" : "not ready");
  Brain.Screen.printAt(10, 122, "Heading: %.1f deg", chassis.get_absolute_heading());
  Brain.Screen.setFont(vex::fontType::mono15);
  Brain.Screen.printAt(10, 144, "F/T:%+4ld/%+4ld  RPM LF/RF:%5.0f/%5.0f",
      static_cast<long>(Controller.Axis3.value()), static_cast<long>(Controller.Axis1.value()),
      LF.velocity(vex::rpm), RF.velocity(vex::rpm));
  Brain.Screen.printAt(10, 164, "N:%ld/%ld L(14/13/12):%d%d%d R(16/15/11):%d%d%d",
      static_cast<long>(chassis.DriveL.count()), static_cast<long>(chassis.DriveR.count()),
      LF.installed(), LM.installed(), LB.installed(), RF.installed(), RM.installed(), RB.installed());
  Brain.Screen.setFont(vex::fontType::mono20);
  // Stay quiet while a recording is sent over USB, so these lines cannot break up its lines.
  if (!recorder_sending() && state.motor_log_timer.time(vex::msec) >= 200) {
    state.motor_log_timer.reset();
    // Each motor reports signed RPM, milliamps, and degrees C; no drive commands are changed.
    printf("DRV F=%ld T=%ld N=%ld/%ld L14=%ld,%ld,%ld L13=%ld,%ld,%ld L12=%ld,%ld,%ld R16=%ld,%ld,%ld R15=%ld,%ld,%ld R11=%ld,%ld,%ld\n",
        static_cast<long>(Controller.Axis3.value()), static_cast<long>(Controller.Axis1.value()),
        static_cast<long>(chassis.DriveL.count()), static_cast<long>(chassis.DriveR.count()),
        lround(LF.velocity(vex::rpm)), lround(LF.current(vex::amp) * 1000), lround(LF.temperature(vex::celsius)),
        lround(LM.velocity(vex::rpm)), lround(LM.current(vex::amp) * 1000), lround(LM.temperature(vex::celsius)),
        lround(LB.velocity(vex::rpm)), lround(LB.current(vex::amp) * 1000), lround(LB.temperature(vex::celsius)),
        lround(RF.velocity(vex::rpm)), lround(RF.current(vex::amp) * 1000), lround(RF.temperature(vex::celsius)),
        lround(RM.velocity(vex::rpm)), lround(RM.current(vex::amp) * 1000), lround(RM.temperature(vex::celsius)),
        lround(RB.velocity(vex::rpm)), lround(RB.current(vex::amp) * 1000), lround(RB.temperature(vex::celsius)));
    fflush(stdout);
  }
  brain_ui::button(brain_ui::previous, "< Prev");
  brain_ui::button(brain_ui::calibrate, "Calibrate", true, true);
  brain_ui::button(brain_ui::next, "Next >");
  brain_ui::button(brain_ui::lift_open, "DR4B Lift");
  brain_ui::button(assist_button, !anti_tip_config::allow_enable ? "Assist LOCK" : (anti_tip_enabled() ? "Assist ON" : "Assist OFF"), anti_tip_ready(), anti_tip_enabled());
  Brain.Screen.render();
}
} // namespace

int brain_menu_tick(int selection, bool allowed, bool imu_ready, bool motors_enabled) {
  const bool touching = Brain.Screen.pressing();
  const bool next = Controller.ButtonX.pressing();
  const bool previous = Controller.ButtonY.pressing();
  brain_ui::Touch touch(allowed && state.initialized && touching && !state.touch,
                        Brain.Screen.xPosition(), Brain.Screen.yPosition());
  const bool next_edge = state.initialized && next && !state.next;
  const bool previous_edge = state.initialized && previous && !state.previous;
  state.initialized = true;
  state.touch = touching;
  state.next = next;
  state.previous = previous;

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
  // X/Y control pneumatics while driving. Consume edges above, but only navigate while disabled.
  if (!motors_enabled && next_edge != previous_edge) {
    const int count = calibration_selection_start + 3;
    selection = (selection + (next_edge ? 1 : count - 1)) % count;
    touch = {}; // A navigation press cannot also operate the newly opened page.
  }

  if (selection < calibration_selection_start) {
    if (touch.hits(assist_button)) {
      // Enable only at rest; disabling is always available while this menu is allowed.
      const bool stopped = abs(Controller.Axis3.value()) <= 5 && abs(Controller.Axis1.value()) <= 5 &&
          fabs(LF.velocity(vex::rpm)) < 5 && fabs(RF.velocity(vex::rpm)) < 5;
      if (anti_tip_enabled()) anti_tip_set_enabled(false);
      else if (stopped) anti_tip_set_enabled(true);
      touch = {};
    } else if (touch.hits(brain_ui::calibrate)) {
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
