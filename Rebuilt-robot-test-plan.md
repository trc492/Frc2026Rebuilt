# Rebuilt robot test plan: library port

Dec 27, 2026 · @Michael

Run the tests in the order below on the Rebuilt robot, one session per day if needed, and record every result in the results sheet at the end. The order goes from basics (boot, gyro, swerve) to the full Auto runs.

The robot code now runs on the newest team libraries (trclib and frclib), the same ones the FTC robots use. With them, the code uses WPILib's robot and field coordinates everywhere, so several numbers on the Dashboard and in the trace logs have different signs or swapped X and Y compared with last season. That is expected; the steps below tell you what to expect. The code itself was tested in simulation: its math, button functions, field zones, start positions, Auto paths and logs. This plan has only what a simulation can't show: wiring, motor and sensor directions, mounting, tuning and real shots.

Nothing was measured again on the robot during the port, so **every direction in this plan is a real test**: if something moves or reads the other way, that is a bug to report, not something to work around.

## The coordinates

- **Field:** the origin (0, 0) is the corner of the **blue** alliance wall on the right of a blue driver. **+X points from the blue wall toward the red wall.** **+Y points to the left of a blue driver.** The field is about 651 in long (X) and 318 in wide (Y). A heading of 0 means the robot faces the red wall; **turning left (counter-clockwise, seen from above) makes the heading larger.** 270 and -90 are the same heading.
- **Robot:** **x is forward, y is left, and turning left is positive.**
- **Turret:** **0 is straight forward, positive turns the turret left** (counter-clockwise, seen from above), negative turns it right. The turret can't turn through the back: its range is about -178 to +170.

## Before you start: two questions

Answer these with the drive team and the people who built the robot before the first session, and write the answers here. Show them to the mentor. The tests that need them say so.

**Q1. Swerve wheel direction for calibration (used in T3).** When the team calibrates the swerve modules with all wheels pointing straight forward, which way does each wheel's bevel gear face (toward the robot's left side, its right side, or the center)? Is it the same for all four modules?

Answer: \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_

**Q2. Driver A button.** In the code, the driver's **A** button does nothing: its intake toggle is turned off (commented out), and the intake runs from the driver's left trigger only. Is that how the driver uses the robot now, or should A toggle the intake?

Answer: \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_

## How to use this plan

- **Do the tests in order.** Later tests rely on earlier ones (for example, driving relies on the gyro and the swerve calibration, vision relies on the turret, and shooting relies on odometry and vision).
- **One person drives, one records.** The recorder fills in the results sheet as you go: Pass, Fail or Not run, plus notes.
- **On a failure:** write down what you saw, keep the robot as it is if you can, and save the trace log. Then move on to the next test unless the failure makes it unsafe or impossible.
- **Save the logs.** The robot writes a trace log (`.log`) and a data log (`.wpilog`) for every enabled mode (Auto, TeleOp, Test). They are in the `trc492/tracelogs` folder: `/u/trc492/tracelogs` on the USB stick, or `/home/lvuser/trc492/tracelogs` if no USB stick is plugged in. A log is closed and renamed when the robot goes back to Disabled, so **disable the robot before you look for the log of a run**. The name starts with the date and time the mode started and ends with the mode, e.g. `..._TELEOP_MODE.log`. Copy all logs of the session (both kinds) and give them to the mentor. Note the trace log file name next to the test in the results sheet.
- **Look for \_ERR and \_FATAL lines.** Unless a step says to expect one, any \_ERR or \_FATAL line in a trace log, or an exception in the Driver Station console, is a failure to report.
- **Safety:** keep hands clear of the robot whenever it is enabled. Several tests move the robot or the turret by themselves (T3, T4, T5, T6, T9, T10): stay out of the robot's path and keep a hand on the Driver Station's disable key (Enter) or the E-stop (space bar). **If anything moves the wrong way, disable first, then write it down.**

## Setup

1. **Get the code.** In GitHub Desktop, pull the latest Frc2026Rebuilt code on the **libport** branch, including the trclib and frclib submodules. If you aren't sure the submodules updated, ask the mentor to check them.
2. **Build and deploy** with WPILib VS Code (Deploy Robot Code). The build must finish with no errors.
3. **Delete the old steer calibration file** before the first enable: with the mentor, remove `SteerZeroCalibration.txt` from the `trc492` folder on the RoboRIO (`/u/trc492` or `/home/lvuser/trc492`). The new code reads this file at startup, and the old one may hold wrong values. T3 writes a new one.
4. **Check RobotParams.Preferences** (in `RobotParams.java`) is as committed. If a step tells you to change something there, change it back afterwards and don't commit the change.
5. **Battery:** bring at least two fully charged batteries (12.8 V or more at rest). Swap when the resting voltage drops below 12.0 V.
6. **Driver Station:** both Xbox controllers plugged in: the driver controller on port 0 and the operator controller on port 1 (as configured in `RobotParams.HwConfig`). Check the laptop clock is correct; log names use the robot's clock, which the Driver Station sets.
7. **Dashboard:** open the dashboard (Elastic, with the team layout `elastic-layout.json`). Several tests read values there, mainly `DriveBase/RobotPose`, `Shooter/TurretPos` and the `Vision/` entries. Turn on `Preferences/DriveBaseStatus`, `Preferences/VisionStatus` and `Shooter/ShowStatus` so they update. The values update while the robot is enabled.
   - **Submitting the Auto choices:** the robot reads the `Auto/` choices (alliance, strategy, start position and so on) only when `Auto/ChoicesSubmit` is set to **true**. It goes back to false by itself when they are read. Submit after every change **and after every robot code restart**.
   - If you forget after a restart, the robot uses what the dashboard shows when you enable and logs a warning ("Auto choices were not submitted"). Submit anyway, so you know what it will run.
   - `Auto/ChoicesSubmit` is not in the team layout. Add it to the Autonomous tab before the first session (it is a boolean under `SmartDashboard/Auto`).
8. **Field:** use the practice field with the AprilTags in place. Bring a tape measure, tape to mark a start position, and a measured 48 in line along the field length (X) and one across it (Y). Mark the blue-wall origin corner so you can measure poses from it.

## Tests

T8 (start positions) and T12 (data log) were completed in simulation and are not in this plan. The other tests keep their numbers.

### T1. Boot and logs

1. Power on the robot and wait for the Driver Station to show Robot Code (green).
2. Watch the Driver Station console during boot: no exceptions or stack traces.
3. Enable **Teleop** for 10 seconds without touching the controls, then disable.
4. Find the new trace log and data log (see How to use this plan).

Pass: no exceptions; one `.log` and one `.wpilog` with the same name (only the extension differs), the name ends with `TELEOP_MODE`; no \_ERR or \_FATAL lines.

### T2. Gyro (Pigeon2) direction

The gyro now reports the heading counter-clockwise positive, like WPILib.

1. Put the robot on the floor. Select **Test** mode on the Driver Station, choose **Subsystems Test** in `Test/Tests` on the dashboard, and enable.
2. Write down the heading (the angle in `DriveBase/RobotPose`).
3. With nobody on the controls, turn the robot **by hand** a quarter turn to the **left**. The heading grows by about 90.
4. Turn it back, then a quarter turn to the right: the heading drops by about 90.
5. Disable.

Pass: the heading grows when the robot turns left and drops when it turns right, by about 90 each time.

### T3. Swerve steer zero calibration

The steer zero calibration now runs for 5 seconds and then saves and applies the zeros by itself.

1. Put the robot on blocks so the wheels are off the floor.
2. By hand, point **all four wheels straight forward**, using a straight edge along each pair of wheels. Turn every wheel so its bevel gear faces the way you answered in **Q1**.
3. In Test mode, choose **Swerve Calibration** and enable. Don't touch the wheels. After about 5 seconds the trace log shows "Steer zeros saved and applied". The dashboard shows the sample count and the zeros while it runs.
4. Disable. Check that `SteerZeroCalibration.txt` is back in the `trc492` folder.
5. Restart the robot code (Driver Station: Restart Robot Code) so everything starts from the new file.
6. Still on blocks, choose **Drive Motors Test** and enable. Each drive motor runs by itself in turn. Watch the wheels: they all stay pointing straight forward, and each one spins so the robot would drive **forward**.

Pass: "Steer zeros saved and applied" in the log; the file exists; after the restart every wheel points straight forward and drives forward in the motor test. If a wheel is off by a few degrees, repeat steps 2 to 5. If a wheel drives backward or points the wrong way, report it.

### T4. TeleOp driving

Check every direction slowly at first.

1. Robot on the floor in open space. On the dashboard, set `Auto/Alliance` to **Blue** and submit the Auto choices (Setup step 7). Enable **Teleop**.
2. If the robot starts field-oriented, press **LeftBumper + B** (driver) to switch to robot-oriented. The trace log says "Setting Mode to: Robot".
3. Check the driving directions with the drive mode the driver uses:
   - Left stick up: the robot drives **forward**.
   - Stick for strafing to the left: the robot strafes **left**.
   - Turn control to the left (stick left or left trigger, depending on the drive mode): the robot turns **left**.
4. **Heading lock:** press driver **DpadUp**. The robot turns to heading 0 (toward the red wall) and stops there without swinging back and forth.
5. Disable.

Pass: every step moves the way described; the heading lock stops within a few degrees; no \_ERR lines.

### T5. Odometry and drive commands

1. Place the robot on a taped start mark facing along the measured 48 in X line, pointing toward the red wall. In Test mode, choose **Subsystems Test** and enable. Write down `DriveBase/RobotPose`.
2. Drive slowly forward 48 in along the tape and stop. **x grows by 48** (within 1 in), y stays the same (within 1 in).
3. Strafe left 24 in along the measured Y line and stop. **y grows by 24** (within 1 in). Disable.
4. Put the robot back on the start mark. Choose **PID Drive**, set `Test/XTarget` to 4 (feet), `Test/YTarget` to 0, `Test/TurnTarget` to 0, `Test/DrivePower` to 0.5, and enable. The robot drives **48 in forward** and stops. Disable.
5. Put it back and repeat with `Test/XTarget` 0, `Test/YTarget` 2: the robot drives **24 in to the left** and stops. Disable.
6. Put it back and repeat with `Test/YTarget` 0, `Test/TurnTarget` 90: the robot turns **left** 90 deg and stops. Disable.

Pass: the odometry matches the tape; the PID drives end within 2 in and 3 deg of the target, measured on the floor. If a distance is always off by the same percentage, write down both numbers (tape and dashboard).

### T6. Turret direction and limits

The turret angle is now counter-clockwise positive: 0 is forward, positive is left. **Do this test with the mentor**, keep a hand on the disable key, and disable at once if the turret drives toward its hard stop at the back and keeps pushing.

The turret reads its absolute encoder when the robot code starts, so the first steps restart the code with the turret at known angles.

1. Robot disabled. Turn the turret by hand to face **straight forward**, then restart the robot code (Driver Station: Restart Robot Code) and wait for Robot Code. In Test mode, choose **Subsystems Test**, enable with nobody on the controls: `Shooter/TurretPos` reads about **0**. Disable.
2. Repeat step 1 with the turret turned by hand about 90 deg to the **left**: about **+90**. If it reads about -90, **stop this test** and report it. Turn it back to forward and restart the code once more.
3. Enable **Teleop**. Push the operator **right stick** a little to the **left**: the turret turns **left**. To the right: it turns right. Disable.
4. In Test mode, choose **Tune Subsystem**, set `Test/SubsystemName` to `Shooter.TurretMotor`, and enable. Press operator **DpadUp** to step to the left (45, 90, 135, 170), waiting for the turret to stop each time. Watch the last step closely: it must stop short of the hard stop at the back (about +170).
5. Press **DpadDown** to step all the way to the right (135, 90, ..., -135, -178). Again watch the last step: it must stop short of the hard stop (about -178). Disable.

Pass: every reading and move is as described; the turret never drives into the hard stop; no \_ERR about the turret.

### T7. Vision

The camera mounting positions were converted to the new coordinates without measuring again. The cameras ride on the turret, so check them with the turret at different angles.

1. Place the robot at a measured spot on the field where the shooter cameras see AprilTags, facing the red wall (heading 0). Measure the robot center's x and y from the origin corner.
2. In Test mode, choose **Vision Test** and enable. On the dashboard, `Vision/LeftShooter` and `Vision/RightShooter` show the AprilTag ID, the target pose and the robot pose. They keep the last values when no tag is seen, so make sure the camera really sees a tag (the numbers keep changing a little).
3. Each camera's **robotPose** is within 3 in and 3 deg of the measured pose, and both cameras agree.
4. Turn the turret with the operator right stick to about +45 and then to about -45 while a camera still sees a tag. **Wait until the turret has stopped**, then read: the robot pose from vision stays the same (within 3 in, 3 deg).
5. Turn the robot by hand to about heading 90 (facing left) and check again.
6. If `Vision/Relocalize` is on, check that `DriveBase/RobotPose` agrees with the vision pose. Disable.

Pass: vision robot poses match the measured poses within the limits at every turret angle. If they are off in a consistent way (for example, the pose is always too far forward, or the heading is off by the turret angle), write down the numbers: they tell the mentor which camera setting is wrong.

### T9. Shooting

1. On the dashboard, set `Auto/Alliance` to **Blue** and submit the Auto choices (Setup step 7). Put the robot in the blue alliance zone in front of the hub, where a camera sees a tag, and enable **Teleop**.
2. Press driver **Start** to turn on goal tracking: the turret turns to aim at the blue hub and the shooters spin up. Drive slowly around the alliance zone: the turret keeps aiming at the hub.
3. From about **5 ft**, **10 ft** and **15 ft** away from the center of the hub: stop, wait 3 seconds, and write down the shooter speeds and their targets (`Shooter/LShooterRPM` and `Shooter/LShooterTargetRPM`, and the same for the right shooter) in the table under the results sheet.
4. At each distance, shoot a few balls (driver right trigger). Write down how many went in, and whether the misses were short or long.
5. Disable.

Pass: the turret aims at the hub; the speeds are within 100 RPM of the targets before shooting; the balls go in. **The simulation showed the shooters settling about 6% below the target, so step 3 matters even if the balls go in.**

### T10. Full Auto runs

**Run each Auto first with nothing in the robot's way and a person on the disable key**, and stop at once if it heads somewhere unexpected.

1. Place the robot at the start position the drive team uses. The robot center is at (x, y, heading):

   | Start position | Blue | Red |
   | --- | --- | --- |
   | Outpost | (173.6, 17.2, 90) | (477.6, 300.5, -90) |
   | Center | (139.6, 158.8, 180) | (511.6, 158.8, 0) |
   | Depot | (173.6, 300.5, -90) | (477.6, 17.2, 90) |

2. On the dashboard, set `Auto/Alliance` to **Blue**, `Auto/Strategy` to **DCMP Auto**, `Auto/StartPos` to that position and the other options as in a match. **Submit the Auto choices (Setup step 7).**
3. Enable **Autonomous**. The robot follows its usual path and scores.
4. Repeat steps 1 to 3 on **Red** with the same options.
5. Only if the drive team will use them: do the same with **Rebuilt Auto** and **Disrupt Auto**.
6. Watch each run for: the robot drives toward the right places, the turret aims at the hub, shots go in, and the climb (if chosen) lines up.

Pass: the usual path on both alliances, with no wrong turns or wrong-side moves; no \_ERR lines. Note the trace log of each run. If the robot suddenly leaves its path, write down when, and whether the turret was swinging.

### T11. Intake, climber, LEDs

1. Enable **Teleop**. Driver **left trigger**: the intake runs **inward** (hold or toggle, per the driver profile).
2. Operator **DpadUp**: the climber **extends**. **DpadDown**: it **retracts** and stops by itself. With LeftBumper these run auto climb on the depot / outpost side: only with the mentor, on the real tower.
3. Operator **X** (hold): the shooters, transfers and feeder run **backward** (unjam). Release: they stop.
4. LEDs: driver **LeftBumper + B** switches the drive orientation and the LEDs show it; they also show when a camera sees an AprilTag.
5. Disable.

Pass: everything works as before the port.

## Results sheet

Fill in one row per test as you go. Use the notes for anything unexpected, even on a pass.

| Test | Result | Date | Trace log file | Notes |
| --- | --- | --- | --- | --- |
| T1. Boot and logs |  |  |  |  |
| T2. Gyro (Pigeon2) direction |  |  |  |  |
| T3. Swerve steer zero calibration |  |  |  |  |
| T4. TeleOp driving |  |  |  |  |
| T5. Odometry and drive commands |  |  |  |  |
| T6. Turret direction and limits |  |  |  |  |
| T7. Vision |  |  |  |  |
| T9. Shooting |  |  |  |  |
| T10. Full Auto runs |  |  |  |  |
| T11. Intake, climber, LEDs |  |  |  |  |

T3 also: the steer zeros from the trace log line "Steer zeros saved and applied": \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_

T9 also:

| Distance | Left RPM / target | Right RPM / target | Balls in / shot | Misses short or long |
| --- | --- | --- | --- | --- |
| 5 ft |  |  |  |  |
| 10 ft |  |  |  |  |
| 15 ft |  |  |  |  |
