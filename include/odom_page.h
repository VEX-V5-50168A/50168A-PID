#pragma once
#include "brain_ui.h"

// Poll while the odometry test page is selected. Returns false when it closes.
bool odom_page_tick(bool allowed, bool imu_ready, brain_ui::Touch touch = {});
