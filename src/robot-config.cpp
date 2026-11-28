#include "vex.h"
#include "calibration.h"

using namespace vex;

brain Brain;
controller Controller(primary);
aivision PinCamera(PORT5); // Claw camera. Select the V5RC Override model in VEXcode.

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
motor rotation_bar(PORT1, ratio18_1, true);
motor rotation_bar2(PORT2, ratio18_1, false);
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
    2.0   // Forward tracking wheel diameter (inches). Unused while there are no tracking wheels.
};

// Define chassis after the motors so they are initialized before the chassis is constructed.
// No tracking wheels: field X/Y comes from the drive motor encoders plus the IMU (ZERO_TRACKER_ODOM).
// Each side is read from the first motor in its group (LF and RF, both 11 W blue motors), so the
// 5.5 W middle motors, which turn a different number of degrees per wheel turn, never enter the math.
// Forward travel = (left + right) / 2; heading = IMU. Wheel slip and sideways pushes are not seen.
Drive chassis(
    ZERO_TRACKER_ODOM,
    motor_group(LF, LM, LB),
    motor_group(RF, RM, RB),
    PORT21, // IMU, not a Rotation Sensor. Keep the robot still during startup calibration.
    calibration_config.drive_wheel_diameter,
    0.75,  // External gear ratio: driving gear teeth / driven gear teeth. Retained from the old robot.
    calibration_config.gyro_scale,

    // Inactive holonomic motor objects: keep these on unused ports, away from the sensors.
    PORT3, PORT4, PORT7, PORT6,

    // Tracking wheel slots, unused in ZERO_TRACKER_ODOM. To add real tracking wheels later, plug
    // Rotation Sensors into these ports and change the mode above to TANK_TWO_ROTATION.
    PORT19, // Forward tracker port (unused).
    calibration_config.forward_tracker_diameter,
    0,     // Forward tracker lateral offset in inches (unused).
    PORT20, // Sideways tracker port (unused).
    -2.0,   // Sideways tracker diameter in inches; the sign sets its direction (unused).
    0       // Sideways tracker longitudinal offset in inches (unused).
);

void vexcodeInit() {
  // Devices are defined manually above; no generated device initialization is needed.
}
