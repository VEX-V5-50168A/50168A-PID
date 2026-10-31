#include "vex.h"
#include "calibration.h"

using namespace vex;

brain Brain;
controller Controller(primary);

// Keep the High Stakes wiring. true reverses a motor; both sides must drive forward together.
// ratio6_1 is the blue 600 RPM cartridge. Set the external gear ratio separately below.
motor LF(PORT11, ratio6_1, false);
motor LM(PORT19, ratio18_1, true);
// TODO: LB is not wired yet. PORT14 is an empty placeholder. Every port may be used by only one
// motor: a drive motor on a DR4B port overwrites the lift commands every loop.
motor LB(PORT14, ratio6_1, false);

motor RF(PORT8, ratio6_1, false);
motor RM(PORT6, ratio18_1, false);
motor RB(PORT20, ratio6_1, false);

// DR4B lift: two motors, mounted mirrored on the left and right, so their directions are opposite.
// Both must raise the lift on R1, or they fight each other. Test each one alone first (see README).
// Power on with the lift fully down.
motor rotation_bar(PORT1, ratio18_1, false);
motor rotation_bar2(PORT10, ratio18_1, true);
motor_group dr4b_motors(rotation_bar, rotation_bar2); // Every lift command goes to both motors.

// DR4B gearing: a 16-tooth gear on each motor drives a 60-tooth gear on the bar, so a motor turns
// 60/16 = 3.75 times as far as the bar. Count the teeth to confirm. If this is wrong, only the
// angle units are off: limits still work, because top_deg is read from the same controller screen.
const double dr4b_gear_ratio = 60.0 / 16.0;

// DR4B speeds and limits (see include/dr4b.h). Angles are degrees the bar turns; 0 is the bottom.
const Dr4bSettings dr4b_settings = {
    100, // Raise speed (%).
    60,  // Lower speed (%). Gravity helps on the way down.
    165,   // Top limit (bar degrees). 0 = no top limit yet: raise the lift with R1 to just below its
         // mechanical top, read "Lift ... deg" on the controller screen, and enter that number here.
    50,  // Slow speed (%) near the top and bottom, so the lift stops close to its target.
    40   // Slow zone (bar degrees, about 56 motor degrees): how far from the top/bottom the slow speed starts.
         // Raise it if the lift still overshoots; lower it if the ends feel sluggish.
};

// Keep the old names and directions for comparison. Check the hardware when changing mechanisms.
motor float_intake(PORT18, ratio18_1, true);
digital_out Grab(Brain.ThreeWirePort.A);
digital_out Doinker(Brain.ThreeWirePort.G);
limit limit_switch(Brain.ThreeWirePort.H); // Press once before a match to select the next auton.

// Replace these with repeated, physically measured calibration results.
const CalibrationConfig calibration_config = {
    3.25, // Drive wheel effective diameter in inches.
    360,  // Raw IMU degrees reported for one physical full turn.
    2.75  // Forward tracker diameter: unused placeholder until a tracker is fitted.
};

// Define chassis after the motors so they are initialized before the chassis is constructed.
// Current setup: motor encoders measure distance, and the IMU measures heading; no field X/Y tracking.
// For one forward tracking wheel, select TANK_ONE_FORWARD_ROTATION and enter measured sensor settings.
// ZERO_TRACKER_ODOM also works without a tracking wheel, but requires the right drive wheel offset.
Drive chassis(
    ZERO_TRACKER_NO_ODOM,
    motor_group(LF, LM, LB),
    motor_group(RF, RM, RB),
    PORT3, // IMU, not a Rotation Sensor. Keep the robot still during startup calibration.
    calibration_config.drive_wheel_diameter,
    0.75,  // External gear ratio: driving gear teeth / driven gear teeth. Retained from the old robot.
    calibration_config.gyro_scale,

    // These four ports are only used for holonomic drive. This project uses a tank drivetrain.
    PORT2, PORT8, PORT17, PORT20,

    // Unused tracking wheel placeholders below; these are not measured settings for your robot.
    PORT4, // Placeholder port for the forward Rotation Sensor; replace with its actual available port.
    calibration_config.forward_tracker_diameter, // Negate if forward travel decreases the sensor reading.
    0,     // Lateral offset from the tracking center to the forward wheel: right positive, left negative (inches).
           // For ZERO_TRACKER_ODOM, enter the positive distance from the center to the right drive wheel here.
    PORT5, // Placeholder sideways sensor; ignored in one-forward-wheel mode.
    2.75,
    0      // Forward/backward offset of the sideways wheel; ignored in one-forward-wheel mode.
);

void vexcodeInit() {
  // Devices are defined manually above; no generated device initialization is needed.
}
