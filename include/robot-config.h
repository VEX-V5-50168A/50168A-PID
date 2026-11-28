#pragma once
using namespace vex;

// Edit hardware ports and drivetrain dimensions in src/robot-config.cpp.
extern brain Brain;
extern controller Controller;
extern aivision PinCamera;
extern motor LF, LM, LB, RF, RM, RB;
extern motor rotation_bar, rotation_bar2; // rotation_bar/rotation_bar2 drive the DR4B lift.
extern motor_group dr4b_motors; // Both DR4B motors.
extern digital_out Grab, Rotate; // Three-wire A for the clamp, B for forward/back.
// extern limit limit_switch;
void vexcodeInit();
