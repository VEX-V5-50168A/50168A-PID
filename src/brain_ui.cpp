#include "vex.h"
#include "brain_ui.h"

namespace brain_ui {
void begin_frame() {
  Brain.Screen.setFont(vex::fontType::mono20);
  Brain.Screen.clearScreen(vex::black);
  Brain.Screen.setPenColor(vex::white);
  Brain.Screen.setFillColor(vex::black);
}

void button(const Rect& rect, const char* label, bool enabled, bool selected) {
  Brain.Screen.setFillColor(!enabled ? "#252B33" : selected ? "#145A92" : "#28445C");
  Brain.Screen.setPenColor(enabled ? "#FFFFFF" : "#89919B");
  Brain.Screen.drawRectangle(rect.x, rect.y, rect.width, rect.height);
  const int x = rect.x + (rect.width - Brain.Screen.getStringWidth(label)) / 2;
  Brain.Screen.printAt(x, rect.y + rect.height / 2 + 6, false, "%s", label);
  Brain.Screen.setPenColor(vex::white);
  Brain.Screen.setFillColor(vex::black);
}
} // namespace brain_ui
