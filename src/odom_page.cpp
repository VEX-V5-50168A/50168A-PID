#include "vex.h"
#include "calibration.h"
#include "odom_page.h"
#include <cmath>

namespace {
struct Page {
  bool open = false;
  bool coasting = false;
  bool pose_valid = false;
  float heading_at_zero = 0;
  Odom pose{};
};
Page page;

struct Point { int x, y; };
constexpr brain_ui::Rect plot{8, 34, 230, 148};
constexpr Point origin{plot.x + plot.width / 2, plot.y + plot.height / 2};
constexpr int grid_pixels = 30;

void draw_robot(Point center, float heading) {
  auto& screen = Brain.Screen;
  const float radians = to_rad(heading);
  const float cosine = std::cos(radians);
  const float sine = std::sin(radians);
  const auto rotate = [&](int x, int y) {
    return Point{center.x + static_cast<int>(std::lround(x * cosine - y * sine)),
                 center.y + static_cast<int>(std::lround(x * sine + y * cosine))};
  };
  const auto line = [&](Point from, Point to) {
    screen.drawLine(from.x, from.y, to.x, to.y);
  };

  const Point corners[] = {rotate(-11, -13), rotate(11, -13), rotate(11, 13), rotate(-11, 13)};
  screen.setPenWidth(2);
  screen.setPenColor("#54D9EE");
  for (int i = 0; i < 4; ++i) line(corners[i], corners[(i + 1) % 4]);
  const Point nose = rotate(0, -19);
  screen.setPenColor("#F4C36A");
  line(rotate(0, 7), nose);
  line(rotate(-5, -13), nose);
  line(rotate(5, -13), nose);
  screen.setPenWidth(1);
}

void draw_plot() {
  auto& screen = Brain.Screen;
  const int right = plot.x + plot.width - 1;
  const int bottom = plot.y + plot.height - 1;
  screen.setFillColor("#101C28");
  screen.setPenColor("#31485F");
  screen.drawRectangle(plot.x, plot.y, plot.width, plot.height);

  screen.setPenColor("#203347");
  for (int x = origin.x - 3 * grid_pixels; x < right; x += grid_pixels) {
    screen.drawLine(x, plot.y + 1, x, bottom - 1);
  }
  for (int y = origin.y - 2 * grid_pixels; y < bottom; y += grid_pixels) {
    screen.drawLine(plot.x + 1, y, right - 1, y);
  }
  screen.setPenColor("#49677F");
  screen.drawLine(plot.x + 1, origin.y, right - 1, origin.y);
  screen.drawLine(origin.x, plot.y + 1, origin.x, bottom - 1);
  screen.setFillColor("#85ACC6");
  screen.setPenColor("#85ACC6");
  screen.drawCircle(origin.x, origin.y, 3);

  // Keep the entire marker in view when the robot moves farther than the initial grid.
  constexpr float marker_margin = 24;
  const float x_limit = (plot.width / 2 - marker_margin) / std::max(1.0f, std::fabs(page.pose.X_position));
  const float y_limit = (plot.height / 2 - marker_margin) / std::max(1.0f, std::fabs(page.pose.Y_position));
  const float scale = std::min(5.0f, std::min(x_limit, y_limit));
  screen.setFont(vex::fontType::mono15);
  screen.printAt(origin.x + 6, plot.y + 16, false, "+Y");
  screen.printAt(right - 25, origin.y - 6, false, "+X");
  screen.printAt(plot.x + 7, bottom - 5, false, "Grid %.1f in", grid_pixels / scale);

  if (page.pose_valid) {
    const Point center{origin.x + static_cast<int>(std::lround(scale * page.pose.X_position)),
                       origin.y - static_cast<int>(std::lround(scale * page.pose.Y_position))};
    screen.drawLine(origin.x, origin.y, center.x, center.y);
    draw_robot(center, page.pose.orientation_deg);
  }
}

void draw(const char* status) {
  auto& screen = Brain.Screen;
  brain_ui::begin_frame();
  screen.printAt(8, 23, "Odom Test");
  draw_plot();

  screen.setFont(vex::fontType::mono15);
  screen.setPenColor("#9CB4C8");
  screen.printAt(250, 61, false, "X (right)");
  screen.printAt(250, 89, false, "Y (forward)");
  screen.printAt(250, 117, false, "Heading");
  screen.printAt(250, 145, false, "From zero");
  screen.printAt(250, 174, false, "%s", status);

  screen.setFont(vex::fontType::mono20);
  screen.setPenColor(vex::white);
  constexpr int value_x = 359;
  if (page.pose_valid) {
    screen.printAt(value_x, 61, false, "%+.2f in", page.pose.X_position);
    screen.printAt(value_x, 89, false, "%+.2f in", page.pose.Y_position);
    screen.printAt(value_x, 117, false, "%.1f deg", page.pose.orientation_deg);
    screen.printAt(value_x, 145, false, "%.2f in", std::hypot(page.pose.X_position, page.pose.Y_position));
  } else {
    for (int y = 61; y <= 145; y += 28) screen.printAt(value_x, y, false, "--");
  }
  brain_ui::button(brain_ui::menu, "Menu");
  brain_ui::button(brain_ui::action, "Zero Pose", page.pose_valid, page.pose_valid);
  screen.render();
}

const char* sample_pose(bool imu_ready, bool zero) {
  if (!page.coasting) return "Pausing driver control";
  if (chassis.drive_setup == ZERO_TRACKER_NO_ODOM) return "Odometry disabled";
  if (!imu_ready || !chassis.Gyro.installed() || chassis.Gyro.isCalibrating()) {
    page.pose_valid = false;
    return "IMU not ready";
  }
  const float heading = chassis.get_unwrapped_heading();
  const float forward = chassis.get_ForwardTracker_position();
  if (!std::isfinite(heading) || !std::isfinite(forward)) {
    page.pose_valid = false;
    return "Waiting for sensors";
  }

  const float sideways = chassis.get_SidewaysTracker_position();
  if (!page.pose_valid || zero) {
    page.pose = chassis.make_odometry();
    page.pose.set_position(0, 0, 0, forward, sideways);
    page.heading_at_zero = heading;
    page.pose_valid = true;
  } else {
    page.pose.update_position(forward, sideways, reduce_0_to_360(heading - page.heading_at_zero));
  }
  if (!std::isfinite(sideways)) return "Side wheel missing";
  return "Ready to hand-push";
}
} // namespace

bool odom_page_tick(bool allowed, bool imu_ready, brain_ui::Touch touch) {
  if (!allowed || touch.hits(brain_ui::menu)) {
    if (page.open) {
      page = Page{};
      calibration_active = false;
    }
    return false;
  }
  if (!page.open) {
    page.open = true;
    calibration_driver_paused = false;
    calibration_active = true;
    touch = {};
  }
  const bool driver_paused = calibration_driver_paused.load();
  if (!page.coasting && (driver_paused || !calibration_driver_running.load())) {
    if (!driver_paused) chassis.drive_stop(vex::coast);
    page.coasting = true;
  }
  draw(sample_pose(imu_ready, touch.hits(brain_ui::action)));
  return true;
}
