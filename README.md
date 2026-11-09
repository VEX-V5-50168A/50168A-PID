# 50168A: JAR v1.2.0 migration

This project migrates your High Stakes code to JAR-Template **v1.2.0**, with English comments.
It is a separate copy; the original project in Downloads is unchanged.

**Configured setup: six drive motors, an IMU on PORT21, two centered 2-inch tracking wheels (forward on PORT19, sideways on PORT20), and a two-motor DR4B lift on PORT10 / PORT1.**
Tracking wheels measure travel, the IMU measures heading, and PID controls the motors. X/Y tracking starts at the autonomous entry.
This configuration still needs downloading and physical checks of tracker signs and center offsets.
The default selection is `Override (empty)`. Its autonomous routine is ready for you to write.

## Where to start

| File | What to edit |
| --- | --- |
| `src/robot-config.cpp` | Motor ports, reversal, wheel diameter, gear ratio, IMU, tracking wheel, and DR4B settings |
| `src/autons.cpp` | Tune PID in `default_constants()`; write the new route in `override_auton()` |
| `src/main.cpp` | Competition flow, startup calibration, auton selection, and driver controls |
| `src/dr4b.cpp` / `include/dr4b.h` | DR4B lift driver control, limits, and auton moves |
| `src/lift_page.cpp` | Brain touchscreen page for moving the DR4B by hand |
| `src/brain_menu.cpp` / `src/calibration.cpp` | Brain touchscreen menu and assisted calibration screens |
| `src/JAR-Template/` | Library motion algorithms; usually leave these alone initially |

## Wiring

**Each port may be used by only one device.** If a drive motor and a DR4B motor share a port, the drive code
overwrites the lift command every loop, so the lift does not move (and the drive stick moves the lift).

| Device | Port | Settings |
| --- | --- | --- |
| Left front / middle / rear | 14 / 13 / 12 | Front/rear blue 600 RPM. Middle 200 RPM (`ratio18_1`). All three reversed based on the observed wheel directions |
| Right front / middle / rear | 16 / 15 / 11 | Front/rear blue 600 RPM. Middle 200 RPM (`ratio18_1`). All three non-reversed |
| IMU | 21 | Keep still during startup calibration; the controller rumbles twice when ready |
| Forward tracking wheel | 19 | 2 inches; reported clockwise for forward travel. Verify the converted forward reading increases |
| Sideways tracking wheel | 20 | 2 inches; initial signed diameter is -2 to match the reported counterclockwise rotation when moving right. Verify the converted sideways reading increases |
| rotation_bar / rotation_bar2 (DR4B lift) | 10 / 1 | Green 200 RPM cartridges, mounted mirrored, so rotation_bar2 is reversed. Replaces the old conveyor |
| float_intake | 18 | Old intake, green 200 RPM cartridge |
| Grab / Rotate / Flippy pneumatics | Three-wire A / B / C | Clamp, forward/back, and claw flip |

The **3.25-inch** drive wheel diameter, **0.75** external gear ratio, and all PID settings come from the old robot.
Update the configuration and retune whenever the new robot's ports, wheels, gearing, weight, or mechanisms change.

## Open and build

In VS Code, **open the entire `50168A-PID` folder** and use the official VEX extension.
Project settings are in `.vscode/vex_project_settings.json`.

This Mac has V5 SDK `V5_20240802_15_00_00` installed. The bundled VEX clang reports `Bad CPU type` here,
so the included build script uses system Clang and the installed ARM toolchain:

```sh
sh build.sh
```

You can also press `Cmd+Shift+B` in VS Code and select `Build V5 (Mac)`.
Outputs are `build/50168A-PID.bin` and `build/50168A-PID.elf`. Building does not upload or run the program.
Other computers can use the official VEX toolchain. This Mac script requires `arm-none-eabi-ld`, `arm-none-eabi-objcopy`, and `arm-none-eabi-size`.
For an SDK installed elsewhere, set `VEX_SDK_PATH` to the SDK root directory containing `vexv5`.

## Write your first new auton

Add commands to `override_auton()` in `src/autons.cpp`. A commented example is already included.

```cpp
chassis.drive_distance(24, 0); // Drive forward 24 inches, holding the starting heading of 0 degrees.
chassis.drive_stop(hold);     // Stop explicitly after settling or timing out.
chassis.turn_to_angle(90);    // Turn to 90 degrees clockwise from the starting heading.
chassis.drive_stop(hold);
chassis.drive_distance(12, 90);
chassis.drive_stop(hold);
```

- Distances are in **inches**, and angles are in **degrees**. Negative distance drives backward; heading 0 is the chosen starting direction.
- `wait(0.5, sec)` means half a second; `wait(0.5, msec)` means half a millisecond.
- v1.2.0 motion functions support chaining and **do not automatically stop the motors when they return**. Call `drive_stop()` before pausing or operating a mechanism at rest.
- A motion can also return because it timed out. Reaching the next line of code does not prove the robot reached its target.
- `drive_distance(distance)` holds the current measured heading; `drive_distance(distance, angle)` uses an explicit target heading.
- With odometry disabled, use `drive_distance()` and `turn_to_angle()`. Coordinate-based motions require odometry.

The `Override (empty)` selection calls this routine. Rename that entry in `src/brain_menu.cpp` after adding a route.
While disabled or running standalone (without field control or a competition switch), tap **Prev / Next**
on the Brain to select an auton, or **Calibrate** to open calibration directly.
Controller X/Y are optional next/previous menu shortcuts while disabled; calibration itself needs no controller.
The six legacy High Stakes routines marked `HS` remain migration references and have not been redesigned for Override.

## Driver controls

- Split-stick Arcade: left stick up/down drives forward/backward; right stick left/right turns.
- The Brain home menu is labelled `Split Arcade`. `F/T` shows raw forward/turn stick readings;
  `RPM LF/RF` compares the front motors on ports 14 and 16. The motor connection digits follow
  the listed port order: `1` means detected, `0` means missing. With the right stick centered,
  a turn reading between -5 and +5 is ignored. Use these readings to separate unintended steering
  from missing motors or unequal mechanical response before applying a side-speed correction.
  While the home menu is visible, the serial terminal also reports a `DRV` line five times per second.
  Each motor entry is `signed RPM,milliamps,temperature C`, labelled by side and port (for example `L13`).
  `N` reports how many motor objects are actually present in each drive group; the intended count is `3/3`.
  This exposes all six motors, including the middle motors, for comparing direction, load and thermal limits.
- Driver arcade uses a continuous 5% deadband and a linear/cubic joystick curve.
  In `main.cpp`'s `usercontrol()`, `throttle_curve = 0.00` and `turn_curve = 0.70`:
  0 is linear after deadband remapping; 1 is cubic, giving finer small inputs.
  Linear throttle gives small inputs more drive voltage for starting both sides.
  Full stick keeps full output. Forward/reverse and left/right are symmetric.
  Combined throttle/turn is scaled together to keep both sides within +/-12 V
  without clipping away their steering ratio. This changes joystick sensitivity;
  it does not add a time-based acceleration ramp. Auton PID keeps its existing output behavior.
- X toggles the clamp on three-wire A. Holding X toggles only once.
- Y toggles the claw flip on three-wire C. Holding Y toggles only once.
- Right moves the claw forward and Left moves it back on three-wire B. Releasing both or pressing both
  keeps the last state. Right writes true and Left writes false; confirm the valve/tubing direction
  on the robot. Up/Down no longer operate pneumatics; the old Up quick turn remains removed.
- Hold R1 to raise the DR4B and L1 to lower it. Releasing (or pressing both) brakes at the current height.
- Double-click R1 to send the DR4B all the way up, or L1 all the way down. It keeps going after you let go;
  pressing R1 or L1 again cancels it and gives you manual control.
- Hold L2 to intake and R2 to reverse the intake, both at 100% velocity; releasing both stops it.
- The controller screen shows the DR4B angle (`Lift ... deg`), and the controller buzzes once when the lift
  reaches its top limit.

## DR4B lift

The lift has two motors, `rotation_bar` (PORT1) and `rotation_bar2` (PORT10), grouped as `dr4b_motors`
so every command goes to both. Their speeds, top limit and slow zone are in `dr4b_settings` in `src/robot-config.cpp`.
Each motor drives the bar through a 16-tooth gear on a 60-tooth gear, so the motors turn 3.75 times as far as the
bar (`dr4b_gear_ratio` in `src/robot-config.cpp`; count the teeth to confirm). All lift angles, including the
controller screen, `top_deg` and the slow zone, are **degrees the bar turns**, so a protractor on the bar matches.
They are counted from the bottom and averaged over the motors that are plugged in, so the
limits keep working if one cable comes loose. 0 is set when the program starts, and again every time the
lift is lowered onto its bottom stop (see "Slowing down and re-zeroing" below).

1. **Start the program with the lift fully down.** That position becomes 0. If the lift was not quite down,
   lowering it all the way with L1 once fixes the 0.
2. **Check each motor's direction on its own**, because two motors turning opposite ways fight each other and can
   burn out or strip gears. Open **DR4B Lift** on the Brain (below), choose **Port 1 only**, and hold **Up** briefly:
   the lift must go **up**. If it goes down, flip that motor's `true`/`false` in `src/robot-config.cpp`. Repeat
   with **Port 10 only**. Use **Both**, or R1/L1, only once each motor raises the lift alone. Mirrored motors end up
   opposite. (Without the Brain page: unplug one motor, test with R1, then swap; restart the program after any
   cable is plugged back in, so both motors count from the same bottom position.)
   (If the motor under test turns the wrong way, R1 pushes into the bottom and L1 raises the lift slowly by at
   most 25 bar degrees, so the lift cannot run away.)
3. `top_deg` starts at 0, which means **no top limit**. Raise the lift slowly with R1 to just below its mechanical top,
   read `Lift ... deg` on the controller screen, enter that number as `top_deg`, then rebuild and upload.
   R1 then stops at that angle, and the controller buzzes once as the lift arrives. It buzzes again only after the
   lift has been lowered more than 10 degrees, so wobbling at the top does not keep buzzing. For a longer buzz,
   change `Controller.rumble(".")` in `src/main.cpp` to `"-"`.
4. Releasing R1/L1 uses the motor's `brake` mode mid-air and `coast` on the bottom stop, so the motors draw no current
   while the lift waits and cannot overheat. Brake does not actively hold the height: if the lift slowly sags, add rubber
   bands to carry its weight. Raising that stalls for 0.5 s (mechanical top or a jam) stops pushing until R1 is released.
   The controller screen shows the hotter lift motor's temperature; V5 motors cut power from about 55 C.

**Slowing down and re-zeroing.** The program checks the lift every 20 ms, so at full speed it used to run
10–20 motor degrees past a limit before stopping, and gear backlash and flex made the reading go below 0 after a
trip down. Now, within `slow_zone_deg` (15 bar degrees) of the top or bottom, the lift moves at `slow_speed` (25%) and stops
close to the limit. Holding L1 at the bottom keeps lowering slowly, past 0 if needed (at most 25 degrees),
until the lift sits on its bottom stop and the motors stop turning for 0.15 s. That spot becomes the new 0
and the lift holds there, so overshoot, backlash and small slips do not add up during a match. The lift is
only re-zeroed near the bottom, so stopping on an object higher up does not change the 0.
If the reading still drifts by tens of degrees on every trip, a gear or sprocket is slipping: fix that on the robot.

**Double-click to go all the way.** Tap R1 (at most 0.3 s), release, and press it again within 0.3 s: the lift
goes to `top_deg` at the raise speed and holds there. The same with L1 lowers the lift onto its bottom stop
(slowing down near the bottom), re-zeros it there, and holds.
The move keeps going after you release; any new press of R1 or L1 cancels it and switches back to manual.
A long press followed by a quick tap does not count, so nudging the height by hand will not send it to the top.
Double-click R1 does nothing special until `top_deg` is measured. A move that takes longer than 3 s stops and
holds where it is. Change `dr4b_double_click_ms` in `include/dr4b.h` to make the timing stricter or looser.

**Brain lift page.** Tap **DR4B Lift** on the Brain menu to move the lift from the touchscreen, for example while
checking motor directions or gearing on the bench.

- The tabs choose **Both**, **Port 1 only** (rotation_bar) or **Port 10 only** (rotation_bar2); the labels follow
  the ports in `src/robot-config.cpp`. With one motor
  chosen, the other is released (coast) so the two cannot fight; the chosen one does all the lifting.
- Hold **Up** or **Down** to move at `slow_speed`, with the usual top limit and bottom stop. Lifting your finger
  stops and holds. A move only starts with a fresh tap on the button.
- The page shows each motor's own bar angle and their average. If the two motors read very differently, one side
  is slipping or was plugged in after startup.
- Opening the page pauses driver control, like calibration; Up/Down work once the driver loop has stopped.
  **Menu** brakes the lift with both motors and gives control back to the controller.
- Motors only move while the robot is enabled. If the page shows **Disabled?** and the lift does not move,
  unplug any competition switch / field cable from the controller (or set the switch to Enable) and run the
  program again. If the drive moves with the controller, the robot is enabled and the warning can be ignored.
- An enabled match or practice autonomous closes the page without touching the motors. Like the calibration
  entries, leaving the selection on this page means autonomous runs no route; go back to **Menu** first.

In autons:

```cpp
dr4b_move_to(80);           // Turn the bar up to 80 degrees and wait until it arrives (gives up after 3 s).
dr4b_move_to(0, 60, false); // Lower to the bottom at 60% without waiting, so the next line runs right away.
```

Targets are kept between 0 and `top_deg`. The lift holds its height after each move and at the end of autonomous.
`dr4b_move_to(0)` goes to the current 0 without re-zeroing; re-zeroing happens in driver control.
The old conveyor commands were removed from the six legacy High Stakes routes; their waits are unchanged.

## Two tracking wheels and odometry

Both tracking wheels are **freely rolling wheels independent of the drive motors**. PORT19 measures forward/backward travel;
PORT20 measures sideways travel. `TANK_TWO_ROTATION` selects this odometry setup; driver control remains left stick forward/backward,
right stick turning. Tracking measurements alone do not automatically correct a manual-driving heading drift.

Both physical wheels are 2 inches in diameter. The forward signed diameter starts at `+2`; the sideways signed diameter starts at `-2`
from the reported shaft directions. The sign reverses the converted distance, not the physical wheel size. Clockwise/counterclockwise
descriptions depend on the viewing side, so verify readings before running a route:

1. Push forward by hand: the converted forward reading must increase. If it decreases, negate `calibration_config.forward_tracker_diameter`.
2. Push right by hand: the converted sideways reading must increase. If it decreases, change the sideways diameter in the Drive constructor from `-2` to `+2`.
3. Both offsets start at zero based on the reported center mounting. The forward offset is the wheel's left/right distance from the rotation center;
   the sideways offset is its front/back distance. Zero is correct only when each wheel's measurement axis passes through that center.
   Rotate in place and check that estimated X/Y stays near the same position; measure and update offsets if it does not.
4. After downloading the sensor configuration, while disabled or running standalone, tap **Calibrate**, then **Distance** on the Brain.
   Measure a straight 48-inch path using the same fixed point on the chassis at both ends. Tap **Start** at the start,
   push straight with the tracker in continuous contact, stop at the end, and tap **Finish**.
   The `Fwd diameter` result is the suggested effective tracker diameter; repeat forward and backward trials,
   copy a consistent result into `calibration_config.forward_tracker_diameter`, then rebuild/upload again.
   This calibrates distance scale. Measure the lateral offset separately and check that rotating in place
   produces little change in the estimated chassis-center X/Y position. This screen calibrates only the forward tracker.
5. `set_coordinates(0, 0, 0)` at the autonomous entry in `main.cpp` starts position tracking. Set the actual starting pose for your route.
6. `drive_distance(24)` now automatically uses the available forward Rotation Sensor for signed forward travel.
   You can also use `drive_to_point(x, y)` or `drive_to_pose(x, y, angle)`. Still call `drive_stop()` when stopping.

In JAR coordinates, 0 degrees points along +Y, and 90 degrees points along +X.
The sideways wheel measures lateral travel; it does not make the drivetrain capable of powered sideways motion.
**`drive_distance()` prefers a configured, installed forward Rotation Sensor** in `TANK_ONE_FORWARD_ROTATION`,
`TANK_TWO_ROTATION`, or `HOLONOMIC_TWO_ROTATION`, with valid tracker dimensions and a ready IMU.
Every 10 ms control iteration it reads the wheel and compensates its turning arc using the IMU and lateral offset.
This measures relative signed forward travel independently of accumulated field X/Y and does not require the
background odometry task to have started. Zero-tracker, sideways-only, and legacy three-wire encoder modes
continue to use the average left/right drive encoders (the first motor in each group).
If the forward sensor is unavailable at the start, use drive encoders. If it disconnects or reports non-finite data
during a move, preserve the distance already measured and use drive-encoder increments for the rest of that move.
A reconnect is considered on the next move. The fallback can suffer drive-wheel slip.
Coordinate-based motions continue to use the background tracked position; this fallback is specific to `drive_distance()`.
These readings provide live distance feedback, not automatic wheel-diameter calibration: measured ground distance
is still needed to establish the scale. An installed sensor cannot detect that its wheel has lifted off the floor.

Three-wire encoders are created only in the corresponding encoder tracking modes.
The current `TANK_TWO_ROTATION` configuration creates none, leaving three-wire ports available for
pneumatics on A/B/C. In encoder modes, reserve each configured encoder's two-port pair exclusively for it.

## Migration changes

- All six old routes now specify their previous target headings explicitly and stop after each PID motion. Distances, turn targets, mechanism commands, and wait durations are retained.
- Starting coordinates are set at the competition auton entry. No-odometry mode does not read uninstalled tracking wheels or start a position task.
- Startup checks and calibrates the IMU. A missing sensor or calibration timeout prevents auton from running; driver control remains available.
- Pneumatic toggles no longer block the driver loop. Auton selection also triggers once per press.
- The chassis is defined after the motors in the same file to ensure initialization order.
- The old Skills routine has comments flagging a voltage spin immediately overwritten by a distance command and the `wait(.5, msec)` delay. Their original behavior is retained pending route review.

The library is based on [official v1.2.0](https://github.com/JacksonAreaRobotics/JAR-Template/releases/tag/v1.2.0), released on 2024-06-13 and the latest official release checked during this migration. Its MIT license is retained.
There are two local library fixes:

1. `Drive::set_coordinates()` only sets heading when odometry is disabled. When resetting active odometry, it stops the previous task first so multiple tasks cannot count the same motion.
2. `Odom::update_position()` wraps heading changes within +/-180 degrees so a 359-to-1-degree turn is not treated as -358 degrees.

## Checks and robot tuning

The default distance settling threshold is now **0.5 inch**, reduced from 1.5 inches.
The distance PID must stay within that sensor-reported error for over 300 ms; the 5000 ms timeout still exits
even when the target has not been reached. This is not a guarantee of the final physical stopping position.
Measure repeated powered 24-inch moves after calibration, tune PID if the robot oscillates or times out,
and consider 0.25 inch only after the tighter setting is reliable. Keep an explicit `drive_stop()` at stops.
Coordinate motions can also exit after crossing their target line, so this threshold is not their only exit condition.

### Dedicated calibration screens

On the Brain touchscreen, tap **Calibrate** to open the three tabs: **IMU scale**,
**Distance**, and **IMU drift**. All calibration controls are on the screen; no
controller is needed. The menu is available **while competition is disabled, or
in standalone driver mode without field control/a competition switch**. In standalone
mode, entering calibration pauses driving and mechanism controls and releases the
drive brakes for hand-pushed measurements. Wait for **Start** to appear before
moving the robot; it appears after any active driver loop acknowledges the pause.
Returning to **Menu** resumes driver control. Calibration never drives the motors; the DR4B only brakes so it stays (about) at its height.
Selecting a calibration entry and starting autonomous
commands no route; driver controls remain normal. Switching tabs, returning to
the menu, or starting an enabled match/practice autonomous discards the measurement. A held touch only
acts once; release before tapping another button. Touches during an enabled match
or practice autonomous are ignored and do not carry over when the menu returns. No calibration result is
automatically applied or saved across restarts.

- **IMU scale:** mark the starting direction on the floor. Tap **+ / -** to choose
  1–5 full turns, tap **Start**, and slowly rotate the robot by hand in one
  direction. After exactly that many turns, align it with the original mark,
  stop moving, and tap **Finish**. The screen uses the unwrapped, raw IMU reading
  to suggest `gyro_scale`. Repeat in both directions and compare results.
- **Distance:** mark a measured straight path (48 inches is the default). Tap **Start**
  with the robot at the start, push it along the path without sliding the wheels,
  stop at the end, and tap **Finish**. Use **-0.1 / +0.1 in** for fine distance
  adjustments or **-12 / +12 in** for larger steps; you can also edit after finishing. The
  suggested drive wheel diameter uses the recorded average encoder increment,
  not a PID target. Forward and backward measurements both work. A configured,
  installed forward Rotation Sensor also gets a tracker diameter suggestion.
  Trials shorter than 6 encoder inches, with opposite encoder signs, more than
  10% left/right disagreement, or more than 5 degrees of net turning are rejected.
- **IMU drift:** tap **Start** and leave the robot completely still for 10 seconds.
  The screen displays heading change and observed degrees per minute. This is a
  diagnostic; it does not compensate gyro bias or prove long-term drift accuracy.

Tap **Reset** to discard readings and repeat. **Menu** returns to the previous auton selection.
Reference adjustments are disabled while recording; **Start** is disabled if the IMU is not ready. Copy
consistent results into `calibration_config` at the top of `src/robot-config.cpp`
and rebuild/upload. The config supplies the live Drive constructor too, so there
is no separate set of calibration-only dimensions. Confirm the actual external
gear ratio before adjusting the effective wheel diameter. The tracker port and
offset still need physical configuration; the placeholder tracker is never read
in `ZERO_TRACKER_NO_ODOM` mode.

These are assisted calibration tools: physical marks and a measured distance
provide the reference. Existing encoders and an IMU alone cannot independently
detect wheel slip, determine true field position, or eliminate accumulated error.
Calibrate IMU scale before using the straight-path heading check, then verify
normal powered driving on the competition surface. Pushing tests do not reproduce
acceleration slip or PID stopping error.

```sh
python3 tests/check_control.py
python3 tests/check_calibration.py
python3 tests/check_drive_distance.py
```

This compiles the actual PID and odometry math on your computer, checking straight motion, heading, heading wrap, tracking wheel offset, and PID settling/timeout behavior.
The migration also compared all six old routes against the original motion targets, mechanism commands, and wait durations, and successfully built the ARM firmware.

**Positioning accuracy has not been tested on the physical robot.** Check wiring and motor directions first, then verify IMU angles, known travel distances, and repeated stopping positions before tuning PID and writing match routes.
A successful build or math check does not mean the old PID settings suit the new robot.

To revert, use the original `Team_A_Official-2025-02-08T11-54-40` project in Downloads. It has not been overwritten.
