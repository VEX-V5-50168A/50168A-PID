#pragma once

namespace brain_ui {
struct Rect {
  int x, y, width, height;
};

// One fresh screen press, sampled by the menu even while competition is enabled.
struct Touch {
  bool pressed;
  int x, y;
  Touch(bool pressed = false, int x = -1, int y = -1)
      : pressed(pressed), x(x), y(y) {}
  bool hits(const Rect& rect) const {
    return pressed && x >= rect.x && x < rect.x + rect.width &&
           y >= rect.y && y < rect.y + rect.height;
  }
};

constexpr Rect previous{8, 188, 136, 44};
constexpr Rect calibrate{152, 188, 176, 44};
constexpr Rect next{336, 188, 136, 44};
constexpr Rect tabs[] = {{8, 4, 148, 40}, {166, 4, 148, 40}, {324, 4, 148, 40}};
constexpr Rect menu{8, 188, 112, 44};
constexpr Rect reset{128, 188, 112, 44};
constexpr Rect action{248, 188, 224, 44};
constexpr Rect fewer_turns{248, 144, 108, 36};
constexpr Rect more_turns{364, 144, 108, 36};
constexpr Rect odom_open{336, 8, 136, 46};
constexpr Rect lift_open{336, 84, 136, 52}; // Main menu: open the DR4B lift page.
constexpr Rect lift_down{128, 188, 168, 44};
constexpr Rect lift_up{304, 188, 168, 44};
constexpr Rect distance_steps[] = {
    {8, 144, 110, 36}, {126, 144, 110, 36},
    {244, 144, 110, 36}, {362, 144, 110, 36}
};

void begin_frame();
void button(const Rect& rect, const char* label, bool enabled = true, bool selected = false);
} // namespace brain_ui
