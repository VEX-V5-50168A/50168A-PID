#include "vex.h"

// Units: distances in inches (1 inch = 2.54 cm), angles in degrees, maximum voltage 12 V.
// Heading 0 is the starting direction of this auton. Positive angles are clockwise; negative distance reverses.
void default_constants() {
  // Arguments: (maximum voltage, kP, kI, kD, startI). startI is the error range for accumulating integral,
  // not a delay. These old robot values are starting points; tune them on the new robot.
  chassis.set_drive_constants(12, 1.5, 0, 10, 0); // Forward/backward distance control.
  chassis.set_heading_constants(9, .4, 0, 1, 0);  // Hold heading while driving.
  chassis.set_turn_constants(8, .4, .03, 3, 15);   // Turn in place with the two sides driving in opposite directions.
  chassis.set_swing_constants(12, .3, .001, 2, 15); // Swing turn using one side of the drivetrain.

  // Arguments: (allowed error, time within that error in ms, maximum runtime in ms).
  // Distance error is in inches; angle error is in degrees. A timeout does not mean the target was reached.
  // Require distance error below 0.5 in for over 300 ms; validate actual stops on the robot.
  chassis.set_drive_exit_conditions(0.5, 300, 5000);
  chassis.set_turn_exit_conditions(1, 50, 3000);
  chassis.set_swing_exit_conditions(1, 50, 3000);

  // Parameters for the new point/pose motions. Use these features only with odometry enabled.
  chassis.drive_min_voltage = 0; // Allow each segment to settle; positive values are used for motion chaining.
  chassis.boomerang_lead = .5;
  chassis.boomerang_setback = 0;
}

void override_R_auton() {
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(80);
  dr4b_move_to(59);
  wait(250, msec); 
  Flippy.set(true);
  wait(250, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, 80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, 80);
}

void override_L_auton(){
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(-80);
  dr4b_move_to(59);
  wait(250, msec); 
  Flippy.set(true);
  wait(250, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, -80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, -80);
}

// All six High Stakes routes are retained below. Calls are migrated; these are not Override routes.
// The new drive_distance(distance) defaults to the measured heading; the old version used the last target.
// Use explicit distance/heading arguments and stop after each segment to preserve the old route intent.
// Grab is the clamp pneumatic; Rotate is the former Doinker lever.
// The old conveyor was replaced by the DR4B, so its commands were removed; the waits around them remain.
// wait(..., sec) uses seconds; wait(..., msec) uses milliseconds. Do not confuse the units.

void override_R_RED_auton(){
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec); // Let the extra reverse move finish before driving forward.
  chassis.drive_distance(10, 0);
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(80);
  dr4b_move_to(59);
  wait(250, msec); 
  Flippy.set(true);
  wait(250, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, 80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, 80);
}

void override_L_RED_auton(){
  Grab.set(true);
  wait(45, msec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(10, 0);   // forward 10.0 in, reached at 2.2 s
  wait(.2,sec);
  chassis.drive_with_voltage(-8, -8);
  wait(1.1,sec);
  chassis.drive_distance(11.9, 0);
  chassis.turn_to_angle(-80);
  dr4b_move_to(59);
  wait(250, msec); 
  Flippy.set(true);
  wait(250, msec);
  dr4b_move_to(46, 100, false);
  chassis.drive_distance(12.6, -80);
  wait(80,msec);
  dr4b_move_to(10, 100, false);
  wait(1, sec);
  Grab.set(false);
  wait(300, msec);
  chassis.drive_distance(-24, -80);
}


void L_left_AWP(){
  chassis.drive_distance(-10, 0);
  chassis.drive_stop(hold);
  chassis.drive_distance(-9, 0);
  chassis.drive_stop(hold);
  Grab.set(true);
  wait(.5,sec);
  float_intake.spin(reverse, 70,pct);
  chassis.turn_to_angle(90);
  chassis.drive_stop(hold);
  chassis.drive_distance(12, 90);
  chassis.drive_stop(hold);
  wait(1.3,sec);
  chassis.turn_to_angle(180);
  chassis.drive_stop(hold);
  chassis.drive_distance(6, 180);
  chassis.drive_stop(hold);
  wait(1.2,sec);
  float_intake.stop(brake);
  chassis.drive_distance(-4, 180);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(-90);
  chassis.drive_stop(hold);
  chassis.drive_distance(14, -90);
  chassis.drive_stop(hold);
  chassis.drive_distance(5, -90);
  chassis.drive_stop(hold);
}

void L_right_AWP(){
  chassis.drive_distance(-10, 0);
  chassis.drive_stop(hold);
  chassis.drive_distance(-9, 0);
  chassis.drive_stop(hold);
  Grab.set(true);
  wait(.5,sec);
  float_intake.spin(reverse, 70,pct);
  chassis.turn_to_angle(270);
  chassis.drive_stop(hold);
  chassis.drive_distance(12, 270);
  chassis.drive_stop(hold);
  wait(1.2,sec);
  float_intake.stop(brake);
  chassis.turn_to_angle(90);
  chassis.drive_stop(hold);
  chassis.drive_distance(16, 90);
  chassis.drive_stop(hold);
  chassis.drive_distance(5, 90);
  chassis.drive_stop(hold);
}


void skills_auton(){
  Grab.set(false);
  Rotate.set(false);
  wait(.75,sec);
  //End Wall Stake
  chassis.drive_distance(6, 0);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(270);
  chassis.drive_stop(hold);
  chassis.drive_distance(24, 270);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(225);
  chassis.drive_stop(hold);
  chassis.drive_distance(9, 225);
  chassis.drive_stop(hold);
  chassis.drive_distance(-7, 225);//End Right Bottom Stake
  chassis.drive_stop(hold);
  chassis.turn_to_angle(90);//Turn North, to Right Top Stake
  chassis.drive_stop(hold);
  chassis.drive_distance(40, 90);//Approach Right Top Stake
  chassis.drive_stop(hold);
  chassis.drive_distance(10, 90);
  chassis.drive_stop(hold);
  chassis.turn_to_angle(140);//Turn to Corner
  chassis.drive_stop(hold);
  chassis.drive_distance(9, 140);
  chassis.drive_stop(hold);
  chassis.drive_distance(-9, 140);//End Right Top Stake; IS CONSISTENT, DO NOT CHANGE
  chassis.drive_stop(hold);
  chassis.turn_to_angle(0);//Turn to Left Top Stake
  chassis.drive_stop(hold);
  float_intake.spin(reverse, 85,pct);
  chassis.drive_distance(53, 0);//Removes ringsin the way
  chassis.drive_stop(hold);
  wait(1,msec);
  Rotate.set(true);
  chassis.drive_with_voltage(12, -12); // Retained from the old route: the next line immediately overrides this command, so it is not a sustained spin.
  chassis.drive_distance(-3, 0);
  chassis.drive_stop(hold);
  wait(1.7, sec);//spin to get rid of rings
  chassis.drive_with_voltage(0,0);
  Rotate.set(false);
  chassis.turn_to_angle(110); // Grab facing the mogo
  chassis.drive_stop(hold);
  chassis.drive_distance(-8, 110); // Back up to grab mogo
  chassis.drive_stop(hold);
  wait(1,msec);
  chassis.drive_distance(-1, 110);
  chassis.drive_stop(hold);
  wait(.5,msec); // The old code waits 0.5 milliseconds. If half a second was intended, verify on the robot before using sec.
  Grab.set(true);
  wait(.1,sec);
  chassis.turn_to_angle(265);//Adjusted angle to facing the corner
  chassis.drive_stop(hold);
  chassis.drive_distance(-18, 265);
  chassis.drive_stop(hold);
  Grab.set(false);
  float_intake.stop(brake);
  chassis.drive_distance(10, 265);//End Left Top Stake
  chassis.drive_stop(hold);
  chassis.turn_to_angle(270);
  chassis.drive_stop(hold);
  chassis.drive_distance(35, 270);
  chassis.drive_stop(hold);
  wait(1, msec);//slow down when approaching Left Bottom Stake
  chassis.drive_distance(5, 270);//work on these
  chassis.drive_stop(hold);
  chassis.turn_to_angle(320);
  chassis.drive_stop(hold);
  chassis.drive_distance(16, 320);
  chassis.drive_stop(hold);
}


void red_AWP(){
 Rotate.set(false);
 /*
 double FieldLength = 153;
 double tileLength = FieldLength/6;
 double tileDiagonalLength = sqrt(2 * pow(tileLength,2.0));
 */
 chassis.drive_distance(-7.5, 0);
 chassis.drive_stop(hold);
 chassis.turn_to_angle(270);
 chassis.drive_stop(hold);
 //chassis.drive_distance(-1);
 wait(.7,sec);
 chassis.turn_to_angle(130);  
 chassis.drive_stop(hold);
 chassis.drive_distance(-24, 130);
 chassis.drive_stop(hold);
 chassis.drive_distance(-5, 130);
 chassis.drive_stop(hold);
 chassis.drive_distance(-3, 130);
 chassis.drive_stop(hold);
 Grab.set(true);
 wait(5,msec);
 chassis.drive_distance(-9, 130);
 chassis.drive_stop(hold);
 chassis.turn_to_angle(0);
 chassis.drive_stop(hold);
 float_intake.spin(forward,77,pct);
 chassis.drive_distance(26, 0);
 chassis.drive_stop(hold);
 wait(5,msec);
 chassis.turn_to_angle(65);
 chassis.drive_stop(hold);
 float_intake.stop(brake);
 Rotate.set(true);
 chassis.drive_distance(30, 65);
 chassis.drive_stop(hold);
 chassis.drive_with_voltage(12, -12);
 wait(1.2, sec);
 chassis.drive_with_voltage(0,0);
 chassis.turn_to_angle(215);
 chassis.drive_stop(hold);
 Rotate.set(false);
 chassis.drive_distance(36, 215);
 chassis.drive_stop(hold);
 chassis.drive_distance(14, 215);
 chassis.drive_stop(hold);
 }
