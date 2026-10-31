#pragma once
#include "brain_ui.h"

// Brain touchscreen page that moves the DR4B by hand, for bench testing (see README).
// It pauses driver control the same way calibration does and only moves the lift after the
// driver loop has stopped. fresh = a new tap this tick; touching/x/y = where the finger is now.
// Returns false once the page closes (Menu tapped, or the menu is no longer allowed).
bool lift_page_tick(bool allowed, bool motors_enabled, brain_ui::Touch fresh,
                    bool touching, int x, int y);
