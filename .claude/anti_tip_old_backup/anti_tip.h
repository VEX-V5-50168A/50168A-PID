#pragma once
void anti_tip_initialize();
bool anti_tip_enabled();
bool anti_tip_ready();
bool anti_tip_set_enabled(bool enabled);
float anti_tip_tilt();
float anti_tip_rate(); // Signed gyro rate in degrees/second; pitch=Y, roll=X.
