# 50168A: JAR v1.2.0 migration

This project migrates your High Stakes code to JAR-Template **v1.2.0**, with English comments.
It is a separate copy; the original project in Downloads is unchanged.

**The chassis uses six drive motors, an IMU on PORT21, and one sideways tracking wheel on PORT7.**
X/Y tracking starts at the autonomous entry.
A driver run can be recorded and turned into auton code: see [Recording a driver run](#recording-a-driver-run).
The Brain defaults to `Override R`.

Quick reference: [Controller buttons](#controller-buttons) · [Practice recording buttons](#practice-recording-buttons).

## Where to start

| File | What to edit |
| --- | --- |
| `src/robot-config.cpp` | Motor ports, reversal, wheel diameter, gear ratio, IMU, tracking wheel, and DR4B settings |
| `src/autons.cpp` | Define autonomous routes and tune PID in `default_constants()` |
| `src/main.cpp` | Competition flow, startup calibration, auton selection, and driver controls |
| `src/dr4b.cpp` / `include/dr4b.h` | DR4B lift driver control, limits, and auton moves |
| `src/lift_page.cpp` | Brain touchscreen page for moving the DR4B by hand |
| `src/brain_menu.cpp` / `src/calibration.cpp` | Brain touchscreen menu and assisted calibration screens |
| `src/recorder.cpp` / `include/recorder.h` | Records a 15-second driver run to the SD card |
| `tools/rec_receive.py` | Receives a recorded run over the Brain's USB cable when there is no SD card |
| `tools/rec_to_auton.py` | Turns a recorded run into auton code (runs on your computer) |
| `tools/rec_plot.py` | Draws a recorded run as a page: path map, actions, replay points, lift and heading |
| `src/JAR-Template/` | Library motion algorithms; usually leave these alone initially |

## Wiring

**Each port may be used by only one device.** If a drive motor and a DR4B motor share a port, the drive code
overwrites the lift command every loop, so the lift does not move (and the drive stick moves the lift).

| Device | Port | Settings |
| --- | --- | --- |
| Left front / middle / rear | 14 / 13 / 12 | Front/rear blue 600 RPM. Middle 200 RPM (`ratio18_1`). All three reversed based on the observed wheel directions |
| Right front / middle / rear | 16 / 19 / 11 | Front/rear blue 600 RPM. Middle 200 RPM (`ratio18_1`). All three non-reversed |
| IMU | 21 | Keep still during startup calibration; the controller rumbles twice when ready |
| Claw AI Vision Sensor | 5 | V5RC Override AI classifications for driver-assisted Pin pickup |
| Sideways tracking wheel | 7 | V5 Rotation Sensor. Calibrate the signed diameter and front/back offset |
| rotation_bar / rotation_bar2 (DR4B lift) | 1 / 2 | Green 200 RPM cartridges, mounted mirrored; rotation_bar is reversed, rotation_bar2 is not |
| Grab pneumatic | Three-wire A | Opens and closes the clamp |
| Rotate pneumatic | Three-wire B | Moves the claw forward and back |

The tank chassis constructor creates only the sideways tracker. No placeholder motors or forward
Rotation Sensor occupy unused Smart Ports. The Brain menu and `DRV` log labels follow the configured motor ports.

The **3.25-inch** drive wheel diameter, **0.75** external gear ratio, and all PID settings come from the old robot.
Update the configuration and retune whenever the new robot's ports, wheels, gearing, weight, or mechanisms change.

## Open and build

In VS Code, open the checkout containing this README and use the official VEX extension.
Project settings are in `.vscode/vex_project_settings.json`.

This Mac has V5 SDK `V5_20240802_15_00_00` installed. The bundled VEX clang reports `Bad CPU type` here,
so the included build script uses system Clang and the installed ARM toolchain:

```sh
sh build.sh
```

You can also press `Cmd+Shift+B` in VS Code and select `Build V5 (Mac)`.
The shell build names the firmware after the checkout folder, for example `build/ai_vision.bin` and `build/ai_vision.elf`.
Other computers can use the official VEX toolchain. This Mac script requires `arm-none-eabi-ld`, `arm-none-eabi-objcopy`, and `arm-none-eabi-size`.
For an SDK installed elsewhere, set `VEX_SDK_PATH` to the SDK root directory containing `vexv5`.

## Write your first new auton

Define a new route function in `src/autons.cpp`. The competition entry in `src/main.cpp` already sets
the starting pose to `(0, 0, 0)`. With that origin, +X is right from the start, +Y is forward, and
90 degrees is clockwise from the starting direction. Waypoints are in inches from the same origin.

```cpp
chassis.drive_to_point(12, 24); // Waypoint 12 inches right and 24 inches ahead of the start.
chassis.drive_stop(hold);
chassis.turn_to_angle(90);     // Align the chassis before the short approach.
chassis.drive_stop(hold);
chassis.drive_distance(-4, 90); // Back up four inches while holding 90 degrees.
chassis.drive_stop(hold);
```

- Distances are in **inches**, and angles are in **degrees**. Negative distance drives backward; heading 0 is the chosen starting direction.
- `wait(0.5, sec)` means half a second; `wait(0.5, msec)` means half a millisecond.
- v1.2.0 motion functions support chaining and **do not automatically stop the motors when they return**. Call `drive_stop()` before pausing or operating a mechanism at rest.
- A motion can also return because it timed out. Reaching the next line of code does not prove the robot reached its target.
- `drive_distance(distance)` holds the current measured heading; `drive_distance(distance, angle)` uses an explicit target heading.
- `drive_to_point(x, y)` steers toward a waypoint using the estimated position. `drive_to_pose(x, y, angle)`
  also takes an approach heading.

For a new selectable route, declare the function in `include/autons.h`. Add its label to `src/brain_menu.cpp`
and its case at the same index in `src/main.cpp`. Set `calibration_selection_start` in `include/brain_menu.h`
to the new number of routes.
While disabled or running standalone (without field control or a competition switch), tap **Prev / Next**
on the Brain to select an auton, or **Calibrate** to open calibration directly.
Controller X/Y are optional next/previous menu shortcuts while disabled; calibration itself needs no controller.
The six legacy High Stakes routines marked `HS` remain migration references and have not been redesigned for Override.

## Driver controls

### Controller buttons

These mappings apply during driver control.

| Control | Action |
| --- | --- |
| Left stick up / down (Axis 3) | Drive forward / backward. |
| Right stick left / right (Axis 1) | Turn left / right; temporarily override pickup steering. |
| Hold **R1** | Raise the DR4B at 85%, slowing to 35% near the configured top. Holding R1 can continue past that height. |
| Hold **L1** | Lower the DR4B at 60%, slowing to 35% near the bottom. |
| Double-tap **R1** | Raise automatically to the configured top (currently 165°). |
| Double-tap **L1** | Open the claw and lower automatically to the bottom stop. |
| **R1 + L1** | Stop lift motion and cancel an automatic lift move. |
| Press **X** | Toggle the claw open / closed once per press; cancel automatic pickup. |
| Press **Left** / **Right** | Retract / extend the claw's Rotate mechanism. Releasing both, or pressing both together, keeps the last position command. |
| Tap **Up** | Arm automatic pickup; tap again to cancel. You still drive forward / backward while pickup steers, adjusts lift height, and closes the claw when its pickup conditions are met. |
| Hold **L2** | Hard-brake the drivetrain and cancel pickup, bypassing the lift-dependent drive ramps. Real-tip protection can still intervene at 12° or more. |

Lift shortcuts continue after release; press either R1 or L1 again to cancel and regain manual control. For a double-tap, the first tap must last no more than 240 ms and the second press must follow within 240 ms of release. R1 or L1 also cancels automatic pickup in the normal pickup mode. **R2**, **Down**, and **Y** have no driver-control action in this version.

When the robot is **disabled**, **X** moves to the next Brain menu selection and **Y** to the previous one. These menu shortcuts are separate from X's claw action during driving.

### Practice recording buttons

Recording and USB transfer are available only without a competition switch or field control connected.

| Control | Action |
| --- | --- |
| Press **A** with sticks and action buttons released | Start the 3-second countdown, then record up to 15 seconds. The IMU must be ready. |
| Press **A** during the countdown | Re-zero the starting pose and restart the countdown. |
| Press **A** again after `Not saved! A again` | Confirm replacement of the unsaved run; press within 3 seconds. |
| Press **B** | Cancel the countdown or USB transfer, finish an active recording early, or dismiss an idle recorder message. |
| Hold **Up** for at least 0.6 s, then release | Send a completed run over USB when one is available. A short tap still controls pickup. |

See [Recording a driver run](#recording-a-driver-run) for saving and receiving files.

### Driving behavior and feedback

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
- Driver arcade keeps a 5% deadband. Throttle in `include/driver_throttle.h`
  rises continuously to 20% output at 15% stick, then to 100% at full stick,
  giving small inputs more voltage to overcome drivetrain friction.
  Normal manual driving applies this response immediately, with no time-based startup ramp.
  With the lift raised, reversing slows to zero before applying the opposite command; with the lift low, reversal is immediate. Turning uses `turn_curve` in `main.cpp`.
  Full stick keeps full output. Forward/reverse and left/right are symmetric.
  Combined throttle/turn is scaled together to keep both sides within +/-12 V
  without clipping away their steering ratio. Auton PID keeps its existing output behavior.
- X toggles the clamp on three-wire A. Holding X toggles only once.
- Tap **Up** to arm automatic pickup and tap it again to cancel. After the selected Pin comes close or disappears from view, the claw closes once and pickup disarms. A completed practice recording can be sent over USB by holding **Up** for at least 0.6 seconds and releasing it.
- Press **Left** to retract Rotate on three-wire B or **Right** to extend it. The valve holds its last command when both buttons are released or both are pressed.
- Hold R1 to raise the DR4B and L1 to lower it. Held R1 can pass `top_deg` at the slow speed. Releasing (or pressing both) brakes at the current height.
- Double-click R1 to send the DR4B all the way up, or L1 all the way down.
  Double-click L1 opens the claw as soon as lowering starts. The open state is set by
  `bottom_shortcut_grab_open` in `src/dr4b.cpp` and defaults to `false`.
  It keeps going after you let go;
  pressing R1 or L1 again cancels it and gives you manual control.
- Hold **L2** for the drivetrain hard brake.
- The controller screen shows the DR4B angle (`Lift ... deg`), and the controller buzzes once when the lift
  reaches its top limit.

### Preview the controller screen on a Mac

Open [the offline controller preview](tools/controller_preview.html) in a browser, or run `open tools/controller_preview.html` from the project root. Tap **↑** to toggle pickup and **X** to toggle the claw. Pick a target and a position, then try a close approach, target loss, or a camera disconnect. The browser plays sample inputs and uses screen layouts generated by the robot's C++ renderer. After editing the renderer, run `python3 tests/check_controller_ui.py --update` to refresh the preview.

If the optional HTML preview is absent, `python3 tests/check_controller_ui.py --renderer-only` checks the controller layouts directly.

Drag the heading slider to rotate the simulated chassis. With pickup armed, click in the simulated camera view to place the Pin. The top line shows the driving mode, IMU heading relative to the chassis heading zero (`H000` through `H359`, or `H---` if unavailable), and the claw valve command (`OPEN` or `CLOSED`). During pickup the second line shows the piece and its camera pixel coordinates (X increases to the right, Y down). A tap to arm gives one short buzz. An automatic close gives two short buzzes and displays its cause for 1.5 seconds. The bottom line gives recorder messages priority. With pickup armed and anti-tip available, it shows the horizontal Pin scale while tracking and button hints while searching. On the scale, `|` marks the claw aim line, `o` is the Pin, and `*` means the Pin is within the eight-pixel steering deadband. Anti-tip diagnostics appear during recovery, while disarmed, or with pickup off. On the preview, text below the screen describes these buzzes.

### Test camera-assisted steering

**Multi-color steering.** The camera task reads all configured colors together. Red, blue and yellow trial signatures are in `pin_colors` in `include/vision_tuning.h`. In the AI Vision Utility, sample each Pin color under field lighting, then copy its RGB, hue and saturation tolerances into that table and rebuild. With no AI lock, the qualifying patch with the best size and alignment score starts a low-speed turn. The controller shows `COLOR` and `Y--`. After an AI sighting, color updates follow a patch within the Pin box with an offset to its center. Once AI confirms a grip row and its matching patch, a fresh observation of that same patch can update the estimated grip row for up to 220 ms through a model dropout. During that interval COLOR with a numeric Y indicates an estimated grip row. COLOR with Y-- provides steering alone. Close decisions require the existing AI pickup evidence. Set `color_assist = false` to compare against AI-only steering.

**Horizontal calibration.** At pickup depth, center a Pin between the jaws in calibration mode. Set `claw_x_offset_px` to the displayed raw X minus 160. The initial -12 pixels is a trial value.

**Height and steering tuning.** Edit `include/vision_tuning.h`. For initial calibration set `calibration_only = true`, rebuild and download. Tap Up, hold the robot at normal pickup depth, and use R1/L1 to position the open jaws. Record the displayed Y separately for a single Pin and for the Cup rim adjoining the Pin. Enter these in `pin_target_y` and `cup_rim_target_y`, set calibration mode to false and rebuild. Y increases down the image. For an upright moving camera a target above its calibrated line calls for raising the lift. Ambiguous pairs and provisional AI frames do not drive the lift. Held coordinates alone do not drive it; the bounded upward prediction below is the exception. The current Pin Y150 and Cup-rim Y170 values are trial settings.

**Upward-motion prediction.** If the same confirmed target moves upward in the image (Y decreases by at least 2 pixels on each of two consecutive steps), a brief valid loss of both AI and color tracking can continue raising the lift. Confirmed AI grip rows and fresh color rows anchored to that grip can establish the trend. The prediction lasts at most **180 ms from the last observed row**, extrapolates by at most **30 pixels**, and commands only upward movement at up to **20% lift speed** when the projected row calls for raising. The controller shows `Predicting lift up`; automatic turning stays stopped. Fresh observations replace the prediction immediately. Stationary/downward motion, weak or changed targets, camera errors, a new pickup session, and calibration mode cannot sustain it. Manual controls and the existing automatic lift top limit still apply. Predictions never establish pickup evidence and disable a pending lost-target close when they command movement. Tune `lift_predict_ms`, `lift_predict_min_step_px`, `lift_predict_max_px`, and `lift_predict_max_pct` in `include/vision_tuning.h`.

**Live preview on a Mac.** Plug a USB-C data cable directly from the AI Vision Sensor into the Mac. In VEXcode V5, a temporary project is enough. Open **Devices → Add a Device → AI Vision → Port 5 → Configure**. Enable **AI Classification**, select **V5RC Override**, and watch the boxes as you move the pieces. Look at the centers, widths, heights and confidence scores for a single Pin, an assembled Cup and Pin, and the same two pieces placed beside each other. For the assembled case, check whether the camera can see both objects from the claw's approach angle. Select **Close → Done** to save the configuration. If the Mac app shows a black preview, enable **System Settings → Privacy & Security → Camera → VEXcode V5** and restart it. [VEX connection guide](https://kb.vex.com/hc/en-us/articles/24065940132756-Connect-the-AI-Vision-Sensor-to-App-based-VEXcode-V5) · [macOS camera permission](https://kb.vex.com/hc/en-us/articles/26884355215636-Allow-Camera-Permissions-for-AI-Vision-Sensor-on-macOS-in-App-based-VEXcode-V5)

**Robot trial.** Connect the sensor to Smart Port 5 on the Brain. With the lens 6 inches above and slightly right of the claw center, point it straight ahead in the pickup position. It can tilt down to keep the Pin visible during approach. Keep the image level left to right. Place a Pin directly ahead of the chassis and check that it appears near the image midline. Then tap **Up** with the right stick centered and move the Pin left and right to check the turn direction.

The camera runs independently of the Brain menu. It requests a snapshot as soon as it sees a new aiming session, then polls at intervals of at least 30 ms. For a new lock, AI Pins meeting 60% confidence and unanchored color patches are ranked within their respective snapshots by box area divided by the sum of pickup_bias_px and horizontal error in pixels. Larger boxes suggest nearer objects. A current lock takes priority over this initial ranking. On initial acquisition a score of at least 60% can start steering on the first sighting, limited to 14%. Switching to a different candidate requires two consistent sightings. Confirmed tracking starts at 10% plus 0.30 percentage points per pixel outside the deadband, capped at 28%. A Pin box spanning at most 48 pixels caps the turn at 16%. Increasing output ramps at 75 percentage points per second after acquisition. Shrinking error reduces output based on a 70 ms lookahead. Before reversing a turn, the first opposite-side sighting stops steering; a second consistent sighting commands the reversal. A provisional sighting alone cannot trigger a pickup. Subsequent frames favor the previously seen Pin near its previous horizontal position and can retain it at 50% confidence. Within 8 pixels the automatic turn stops. Tap **Up** again to cancel. The right stick temporarily suspends pickup, which needs a fresh lock when the stick returns to center. **X** takes manual control of the clamp and **L2** applies the hard brake. Either cancels pickup. Loss of the Pin or camera, or a sample older than 150 ms, stops the automatic turn.

For example, `C+P X190 Y120` places the visible Pin 42 pixels right of the initial claw aim line (X148) at row 120. The boxes suggest the Pin is in a Cup. `PIN` indicates a Pin with no apparent Cup attached, and `C+P?` indicates an uncertain pairing. All three follow the visible Pin. The driver controls approach. The DR4B follows the grip row while pickup is armed, with a five-pixel vertical deadband. R1 or L1 takes manual control and cancels pickup. With pickup armed and a Pin tracked, either of two conditions closes the claw once. Two consecutive strong near frames with the same grip type, aligned on both axes and spanning at least 120 pixels, trigger a close. When neither processor supplies a usable target, automatic turning stops. The controller keeps the last observed coordinates for up to 350 ms across brief misses, then shows `Reacquiring Pin` for a confirmed track. Two nearby sightings may establish a lock across a brief miss, but near-close evidence must still come from consecutive sightings. The target must stay missing for at least 400 ms and five valid snapshots to trigger a lost close. Its last strong box must also have spanned at least 90 pixels and been aligned on both axes. Otherwise pickup keeps searching. A disconnect or read error clears the lock and cannot trigger a close. `Check cam port N` means the Brain cannot see an AI Vision Sensor at that port. `Camera read failed` indicates a failed snapshot from a detected sensor. For the 6-inch mount, measure the box span at actual pickup depth and adjust `close_pin_span_px` in `src/pin_aim.cpp`. The 120-pixel default is a trial value.

## DR4B lift

The lift has two motors, `rotation_bar` (PORT1) and `rotation_bar2` (PORT2), grouped as `dr4b_motors`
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
   with **Port 2 only**. Use **Both**, or R1/L1, only once each motor raises the lift alone. Mirrored motors end up
   opposite. (Without the Brain page: unplug one motor, test with R1, then swap; restart the program after any
   cable is plugged back in, so both motors count from the same bottom position.)
   (If the motor under test turns the wrong way, R1 pushes into the bottom and L1 raises the lift slowly by at
   most 25 bar degrees, so the lift cannot run away.)
3. Set `top_deg` to 0 while measuring a new top angle. Use the Brain lift page to raise the lift slowly to just below
   its mechanical top, read the bar angle, enter it as `top_deg`, then rebuild and upload.
   Double-click R1 stops at that angle, and the controller buzzes once as the lift arrives. It buzzes again only after the
   lift has been lowered more than 10 degrees, so wobbling at the top does not keep buzzing. For a longer buzz,
   adjust the top-alert rumble in `ControllerFeedback` in `src/main.cpp`.
4. Releasing R1/L1 uses the motor's `brake` mode mid-air and `coast` on the bottom stop, so the motors draw no current
   while the lift waits and cannot overheat. Brake does not actively hold the height: if the lift slowly sags, add rubber
   bands to carry its weight. Raising that stalls for 0.5 s (mechanical top or a jam) stops pushing until R1 is released.
   The controller screen shows the hotter lift motor's temperature; V5 motors cut power from about 55 C.

**Slowing down and re-zeroing.** The driver loop now checks the lift every 10 ms. With the former 20 ms loop, at full speed it used to run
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

- The tabs choose **Both**, **Port 1 only** (rotation_bar) or **Port 2 only** (rotation_bar2); the labels follow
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

## Odometry with one sideways tracking wheel

`src/robot-config.cpp` selects `TANK_ONE_SIDEWAYS_ROTATION`.

- Forward travel is the mean of the **LF** and **RF** motor encoder readings converted to inches.
  Equal and opposite encoder changes cancel during an in-place turn.
- The PORT7 tracking wheel measures sideways travel. The IMU measures heading.
  Odometry combines these readings every 5 ms and compensates for the wheel's front/back offset during turns.
- During a sensor gap, odometry uses the drive encoders and IMU. The first valid sideways reading
  after reconnecting establishes a fresh baseline.

The sideways wheel uses a signed diameter of `-2.0` inches and a rear offset of `+7.5` inches.
With heading at zero, push the chassis to its right and confirm that X increases. Change the diameter sign if it
decreases. Set the offset to the wheel's front/back distance from the center of rotation, positive behind
the center and negative ahead.

Drive-wheel slip still affects the forward estimate. Use **Calibrate** on the Brain to check the drive
wheel diameter and IMU scale.

### Test odometry on the Brain

Tap **Odom Test** on the Brain home menu while disabled or in standalone driver mode. Wait for
**Ready to hand-push**. The page releases the drive brakes and shows a top-down robot marker, its IMU
heading, X/Y in inches, and the straight-line distance **From zero**. **Zero Pose** uses the present
position and heading as the test origin.

1. Tap **Zero Pose**, then push the robot directly right. X should increase while Y and heading stay
   near zero.
2. Tap **Zero Pose** again, turn the robot in place through 360 degrees, and compare **From zero**
   with the start.
3. Tap **Menu** to return to the selected auton and resume standalone driver control.

## Recording a driver run

Drive a 15-second run by hand, save it, and turn it into a first draft of auton code.
Recording targets one sample every **10 ms (100 Hz)**, about **1,500 rows** for a full run.
The loop includes control and display work in that period. If a loop runs late, samples keep their actual
timestamps; missing times are not filled with duplicate readings. This is a target rate, not a hard real-time guarantee.
It works only **without** a competition switch or field control, so it can never interrupt a match.
With a microSD card (FAT32) in the Brain the run is saved there; without one it stays in the Brain's
memory until you send it over the USB cable.

1. Place the robot at its starting spot and wait for the two startup rumbles (IMU ready).
2. With the sticks and action buttons released, press **A**. The controller rumbles once and shows
   `REC starts in 3`, then **2**, then **1**. This spot and direction become (0, 0) and heading 0.
   The drive, lift and pneumatic controls pause during the countdown. Press **A** again
   to re-zero and restart the full countdown, or **B** to cancel. Release pneumatic buttons before the start.
3. A longer rumble signals the start: recording begins automatically after **3 seconds**, even if you have
   not moved yet. The countdown is outside the 15-second run. Drive the route after this signal.
   One short rumble means 3 seconds are left. Press **B** to finish early.
4. At the end the robot brakes while saving. Normal driver control then resumes, so release the sticks and action buttons.
   - **With an SD card** the controller shows `Saved rec_001 15.0s`. Each run gets the next free number.
     Copy the file to your computer.
   - **Without an SD card** it shows `15.0s: hold Up USB`. **Do not stop the program or turn the Brain off**:
     the run exists only in memory. Plug a USB cable from your computer **into the Brain** (not the controller;
     through the controller the radio is far too slow for this), close the VS Code / VEXcode terminal for this
     robot so the port is free. This Mac can receive automatically after a one-time setup:

     ```sh
     python3 tools/rec_autostart.py install
     ```

     The receiver starts now and at login, waits for USB, saves successive runs to `recordings/`, and
     reconnects when the cable is plugged back in. Plug in the Brain, wait about two seconds, then hold
     **Up** for 0.6 seconds and release. There is no terminal command to run for each recording.
     Check `build/rec-receiver.log` for `Saved ...`. Use `python3 tools/rec_autostart.py uninstall`
     to remove automatic startup.

     For a one-time manual receive, run:

     ```sh
     python3 tools/rec_receive.py
     ```

     When it says `Listening`, hold **Up** for 0.6 seconds and release. The controller shows `USB sending ..%`, then
     `PC verifying file`. Sending a full run takes about 5 seconds. The Brain sends a SHA-256 digest of the
     entire CSV, and the computer checks it against the received bytes. The computer writes and flushes a
     temporary file, verifies its hash by reading it back, publishes `recordings/rec_001.csv`, and returns
     the run id, row count and hash in a confirmation. The controller then shows **`PC saved: SHA256 OK`**
     and rumbles twice. A missing confirmation for 5 seconds shows `No ACK: hold Up`; hold **Up** and release again.
     Resending a saved run during the same receiver session returns its confirmation again.
     The receiver also accepts files from older robot programs, whose controller still shows `check PC`.
     New confirmations require downloading the updated robot program to the Brain.
     Every line also carries a checksum. If any were damaged, the script reports missing rows or a hash
     mismatch, and holding and releasing **Up** again fills the gaps. **B** stops a send; once nothing is recording or sending, **B** clears the recorder message and returns the controller to the normal driving screen (the run stays in memory). If the cable is pulled, plug it
     back in, then hold **Up** and release. Pressing **A** while the run in memory has neither an SD save nor a verified PC save shows
     `Not saved! A again`; a second **A** within 3 seconds replaces it with a new recording. A recording cut off
     partway (competition control connected, calibration, mode change) is discarded and cannot be sent.
     The project's VEX interactive terminal is disabled so the background receiver can own the USB user
     port. Enable `vexrobotics.vexcode.General.EnableUserTerminal` again when returning to VEX terminal debugging.
5. Preview the generated route code.

   ```sh
   python3 tools/rec_to_auton.py recordings/rec_001.csv --name recorded_auton
   ```

   Copy the reviewed function into `src/autons.cpp` and register it as a new route. Build, upload, and
   place the robot on the same starting spot before running it. The optional `--install` flag replaces
   the existing function named by `--name`.
6. To see the run before replaying it, draw it:

   ```sh
   python3 tools/rec_plot.py recordings/rec_001.csv --open
   ```

   This writes `recordings/rec_001.html` and opens it in your browser (it works offline). It shows the path
   from above (forward and backward driving in different colors), every action where it happened, the
   estimated endpoints of the numbered `drive_distance` commands, lift angle and heading over time, and the generated
   code. Drag the slider, press **Play**, or hover a chart to move the robot along the path.

How the run becomes code: every pneumatic or lift action, and every change between forward and
backward, ends a drive, so the action happens where you did it. Between those places the path is reduced to
as few points as stay within 1.5 inches of where you drove (`--tolerance` changes this). Your speed is not
copied: each motion runs as fast as its PID settings allow, so a slow, careful recording is fine.

The file also holds the raw left/right travel, motor voltage and current, for looking at a run in a spreadsheet.
The generated code is a draft: expect to adjust points, waits and exit conditions on the field.
**This has not been run on the physical robot yet**, including the USB send: the receive script was only tested
against a simulated serial port.

## If you add a forward tracking wheel later

For `TANK_TWO_ROTATION`, install a freely rolling forward wheel with its own Rotation Sensor on an unused Smart Port;
PORT19 is used by the right middle drive motor. Keep the sideways Rotation Sensor on PORT7. Use the full
`Drive` constructor with `TANK_TWO_ROTATION` in `src/robot-config.cpp`, supplying both tracker ports and dimensions.

Both physical wheels are 2 inches in diameter. The forward signed diameter starts at `+2`; the sideways signed diameter starts at `-2`
from the reported shaft directions. The sign reverses the converted distance, not the physical wheel size. Clockwise/counterclockwise
descriptions depend on the viewing side, so verify readings before running a route:

1. Push forward by hand: the converted forward reading must increase. If it decreases, negate `calibration_config.forward_tracker_diameter`.
2. Push right by hand: the converted sideways reading must increase. If it decreases, change the sideways diameter in the Drive constructor from `-2` to `+2`.
3. Measure the forward wheel's left/right offset from the rotation center. Use the sideways wheel's front/back offset from the same center.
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

Three-wire encoders are created only in the corresponding encoder tracking modes. The current configuration
uses a smart port for the tracking wheel and three-wire ports A and B for the pneumatics.
In encoder modes, reserve each configured encoder's two-port pair exclusively for it.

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
python3 tests/check_pin_aim.py
python3 tests/check_calibration.py
python3 tests/check_drive_distance.py
python3 tests/check_recorder.py
```

This compiles the actual PID and odometry math on your computer, checking straight motion, heading, heading wrap, tracking wheel offset, and PID settling/timeout behavior.
The migration also compared all six old routes against the original motion targets, mechanism commands, and wait durations, and successfully built the ARM firmware.

**Positioning accuracy has not been tested on the physical robot.** Check wiring and motor directions first, then verify IMU angles, known travel distances, and repeated stopping positions before tuning PID and writing match routes.
A successful build or math check does not mean the old PID settings suit the new robot.

To revert, use the original `Team_A_Official-2025-02-08T11-54-40` project in Downloads. It has not been overwritten.

Recording conversion now emits `drive_distance(signed_inches, imu_heading)` and `turn_to_angle()`. Distance comes from the mean of the two drive encoder readings; reverse travel is negative. Recorded X/Y is used only to simplify the curve into segments and display the preview, not as replay targets. Curves become approximate straight legs and need field tuning.

### Recording replay sequencing

The converter tracks nonblocking lift moves. Before issuing another lift target, operating stopped pneumatics, or ending the route, it emits `dr4b_wait_for(target)` (2 bar degrees for 50 ms, maximum wait 3 s). A timeout holds the lift and returns from the route. A lift that overlaps a recorded chassis turn is started before that turn where the detected event boundaries permit it. Stopped pneumatic actions get at least 300 ms of dwell; this is not a sensor-confirmed completion.

Generated routes remain approximations: speed, total duration, curved paths and exact overlap depend on the actual robot. Preview before installing; `--install` replaces manual edits in the selected function.

### Autonomous menu routing

The Brain menu selects exactly one routine: `Override R`, `Override L`, `Override R RED`, `Override L RED`, `Blue Toggle+Pin`, or `Red Toggle+Pin`, in that order (indices 0–5). Default is `Override R`. Return from the calibration, lift, or odometry test page to the menu before running the selected route.

Add a top-level `void my_route_auton() { ... }` in `src/autons.cpp` and build normally. The Brain lists routes in source order after downloading. Use an optional preceding `// menu: My Route` for a display label or `// menu: hidden` for legacy code. To add a recording, use `python3 tools/rec_to_auton.py recordings/rec_001.csv --name my_route_auton --install`, then rebuild and download.


**Toggle + Pin setup.** In Appendix A audience view, start at the center Toggle on the right wall for blue or the left wall for red. Align the robot centerline at y = 70.19 in, rear touching the perimeter and front facing straight into the field. Start with the lift zeroed at the bottom, the alliance/yellow preload vertical with alliance color up, and the toggle actuator clear of the paddle. Confirm a legal starting footprint and coordinate with the partner. The route assumes the standard neutral Toggle and one detent per rear contact. Blue makes one forward/reverse cycle and red makes two, then drives diagonally to the upper-right blue Goal (116.98,116.99) or lower-left red Goal (23.57,23.53). The final 5 in use lower voltage. Goal position comes from field geometry, encoders and IMU. The robot has no feedback confirming wall contact, Toggle color, or a successful deposit. Set rear_to_pivot and pivot_to_pin in `src/autons.cpp` from real measurements. Check the lift's approach/release angles, clearance during the turn, the reverse duration, and the 15 s window on a regulation field. [Official field drawings](https://manuals.vex.com/v5/override/v2.1/appendix-a/)


### Anti-tip driver assist

On in driver control once the IMU has calibrated with the robot roughly level (no Brain button); the Brain home menu shows `Tip assist: ON/OFF`. Autonomous is unaffected.

- When front/back tilt reaches 12 degrees, the assist takes over forward/back drive (turning is zeroed) and drives toward the side the robot is falling: nose lifting -> drive backward, nose dropping -> drive forward. Correction starts at 60% and adds 5% per extra degree, up to 100%.
- Early catch watches the predicted tilt 0.15 s ahead: a robot at least 5 degrees over and falling fast can be caught before it reaches 12 degrees, after two qualifying loops in a row. This is enabled with the lift raised (above 40 degrees of bar), or for 300 ms after releasing the sticks from fast forward/backward motion at any lift height. That release requires both the prior forward command and measured wheel speed to exceed 25% in magnitude. The brief exception survives the wheels stopping, ends after the first catch, and does not apply to L2 braking. Low-speed stops retain their rebound guard. Otherwise only a real 12-degree tilt can trigger protection.
- It hands back once the predicted tilt is under 4 degrees. Over the next 0.4 s the drive blends from the last correction to the driver's command; a very short correction gets a proportionally smaller fade. Once measured tilt is inside 4 degrees, equal or stronger input in the correction's direction takes over immediately. Slowing or reversing still uses the fade. With both sticks centered and measured tilt inside 4 degrees, the remaining fade is canceled immediately.
- If the tilt has not recovered after 1.2 s (ramp, platform, bad baseline, loose IMU) it gives up and stays off until the robot is level again, unless the real tilt then gets 5 degrees worse for two loops in a row (a real fall), which re-arms it. A single jolt does not.
- One activation pushes in one direction only: if the tilt crosses to the other side while correcting, it hands back instead of reversing.
- The whole per-loop drive decision (hard brake, lift ramp, anti-tip, fade-out) lives in `include/drive_assist.h` and is covered by `tests/check_control.py`.
- Tilt is measured from how the robot sat during startup IMU calibration, so start level and still. If the robot was tilted more than 5 degrees at calibration, the assist stays OFF for that run (restart level to arm it).
- While the assist is correcting or the robot is still ramping to a stop, a recording cannot be armed. When a recording is armed or finishes (the recorder brakes the drive and may pause to save), the lift ramp restarts from 0, so the robot never resumes a stale speed on its own.
- Startup and same-direction acceleration are immediate at every lift height (`slowest_start_s = 0`). With the lift raised, deceleration remains gradual: full -> stop takes up to 0.6 s at the top, scaling down to instant at 40 degrees of lift and below. Reversing slows to zero before accelerating in the opposite direction. Tune `lift_ramp` in `include/driver_throttle.h`.
- Hold **L2** for a hard brake (`brake`) at any lift height, skipping the ramps. Controller line 1 shows `BRAKE` when the hard brake is applied. A short rumble confirms both front motor speeds are below 10 RPM. Only a real 12-degree tip still lets the assist take over while braking.
- Controller line 1 shows `IDLE` for a normal stop, `REC BRK` for a recorder stop, `TIP` during a tip correction, `DRIVE` while driving, or `CAL` during calibration. Line 2 shows lift angle and motor temperature during these modes, with a brief close notice in manual mode after automatic pickup.
- With recorder messages cleared and pickup off, controller line 3 reads e.g. `ON x1 P+3 R-14`: whether the assist is armed, how many times it has fired, and the largest pitch and roll change (degrees) since driver control started. The IMU faces the right drivetrain, so front/back tilt is `R` (nose up +) and side lean is `P`. The controller gives one long rumble each time it fires. After a tip: a large `R` with `x0` means the assist did not react; `OFF` means it disarmed at startup (not level, or IMU not ready).
- Sideways tipping cannot be corrected by a tank drive.

Before driving, check the IMU axis and sign while disabled: lift the front by hand and watch `P` (pitch) and `R` (roll) on the Brain home menu. In `src/main.cpp`, set `tip_use_pitch` to the axis that changes, and set `tip_tilt_sign = -1` if it goes negative when the front lifts. `anti_tip_on = false` removes the assist. Thresholds and strength are at the top of `include/anti_tip.h`. Not yet validated on hardware.

### Neutral anti-tip rebound fix

At the transition to centered sticks or L2 braking, a low-speed stop requires both the previous shaped forward command and the measured wheel speed to be at most 25% in magnitude. Wheel speed uses the fastest absolute RPM among the four front/rear blue motors (150 RPM = 25%); missing or invalid feedback does not qualify. After a low-speed stop, the rate-predicted early catch stays inhibited while the sticks remain centered or L2 stays held, so lingering rebound below 12 degrees cannot restart corrections. Resuming driving clears this inhibition. A real tilt of at least 12 degrees can still trigger protection when the robot is not already recovering.

When both sticks are centered and recovery returns the measured tilt inside 4 degrees, residual assist fade is canceled and its stored ramp output is cleared. Other neutral recoveries inhibit the early catch for 300 ms, or until driving resumes. The existing lift ramp still brings low-speed motion to zero without reversing. Tune `low_speed_stop_pct`, `neutral_rearm_ms`, and the brief fast-stop exception `fast_stop_early_ms` in `include/drive_assist.h`. Control tests cover these command transitions; mechanical rocking and recovery performance still require robot testing.
