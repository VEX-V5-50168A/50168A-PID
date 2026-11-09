#include "vex.h"
#include "calibration.h"

using namespace vex;

brain Brain;
controller Controller(primary);

// Drive wiring: true reverses a motor so positive input moves both sides forward.
// ratio6_1 is the blue 600 RPM cartridge. Set the external gear ratio separately below.
motor LF(PORT14, ratio6_1, true);
motor LM(PORT13, ratio18_1, true);
motor LB(PORT12, ratio6_1, true);
motor RF(PORT16, ratio6_1, false);
motor RM(PORT15, ratio18_1, false);
motor RB(PORT11, ratio6_1, false);
motor float_intake(PORT9, ratio6_1, true);
// DR4B lift: two motors, mounted mirrored on the left and right, so their directions are opposite.
// Both must raise the lift on R1, or they fight each other. Test each one alone first.
// Power on with the lift fully down.
motor rotation_bar(PORT10, ratio18_1, false);
motor rotation_bar2(PORT1, ratio18_1, true);
motor_group dr4b_motors(rotation_bar, rotation_bar2); // Every lift command goes to both motors.

// DR4B gearing: a 16-tooth gear on each motor drives a 60-tooth gear on the bar, so a motor turns
// 60/16 = 3.75 times as far as the bar. Count the teeth to confirm. If this is wrong, only the
// angle units are off: limits still work, because top_deg is read from the same controller screen.
const double dr4b_gear_ratio = 60.0 / 16.0;

// DR4B speeds and limits (see include/dr4b.h). Angles are degrees the bar turns; 0 is the bottom.
const Dr4bSettings dr4b_settings = {
    85, // Raise speed (%).
    60,  // Lower speed (%). Gravity helps on the way down.
    165,   // Top limit (bar degrees). 0 = no top limit yet: raise the lift with R1 to just below its
         // mechanical top, read "Lift ... deg" on the controller screen, and enter that number here.
    35,  // Slow speed (%) near the top and bottom, so the lift stops close to its target.
    40   // Slow zone (bar degrees, about 56 motor degrees): how far from the top/bottom the slow speed starts.
         // Raise it if the lift still overshoots; lower it if the ends feel sluggish.
};

// Pneumatics: A grabs (X toggle); B moves forward/back (Right=true, Left=false); C flips (Y toggle).
// Check the valve/tubing direction on the robot to confirm true extends the B mechanism.
digital_out Grab(Brain.ThreeWirePort.A);
digital_out Rotate(Brain.ThreeWirePort.B);
digital_out Flippy(Brain.ThreeWirePort.C);

// Replace these with repeated, physically measured calibration results.
const CalibrationConfig calibration_config = {
    3.25, // Drive wheel effective diameter in inches.
    360,  // Raw IMU degrees reported for one physical full turn.
    2.0   // Forward tracking wheel diameter (inches); verify effective diameter by measured travel.
};

// Define chassis after the motors so they are initialized before the chassis is constructed.
// Two 2-inch tracking wheels plus the IMU provide field X/Y tracking during autonomous.
// Zero offsets assume both measurement axes pass through the chassis rotation center.
Drive chassis(
    TANK_TWO_ROTATION,
    motor_group(LF, LM, LB),
    motor_group(RF, RM, RB),
    PORT21, // IMU, not a Rotation Sensor. Keep the robot still during startup calibration.
    calibration_config.drive_wheel_diameter,
    0.75,  // External gear ratio: driving gear teeth / driven gear teeth. Retained from the old robot.
    calibration_config.gyro_scale,

    // Inactive holonomic motor objects: keep these on unused ports, away from the sensors.
    PORT3, PORT4, PORT5, PORT6,

    PORT19, // Forward tracker: reported clockwise when moving forward.
    calibration_config.forward_tracker_diameter, // Forward travel must increase the converted reading.
    0,     // Lateral offset (inches); verify the wheel's measurement axis passes through the rotation center.
    PORT20, // Sideways tracker: reported counterclockwise when moving right.
    -2.0,   // Initial sign from the reported direction; verify rightward travel increases the converted reading.
    0       // Longitudinal offset (inches); verify by rotating in place without an X/Y position change.
);

void vexcodeInit() {
  // Devices are defined manually above; no generated device initialization is needed.
}
