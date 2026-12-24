# Rebuilt robot test plan: library port

Dec 23, 2026 · @Michael

Run the tests in the order below on the Rebuilt robot, one session per day if needed, and record every result in the results sheet at the end. The order goes from basics (boot, gyro, swerve) to the full Auto runs.

The robot code now runs on the newest team libraries (trclib and frclib), the same ones the FTC robots use. With them, the code uses WPILib's robot and field coordinates everywhere, so several numbers on the Dashboard and in the trace logs have different signs or swapped X and Y compared with last season. That is expected; the steps below tell you what to expect. Nothing was measured again on the robot during the port, so **every direction in this plan is a real test**: if something moves or reads the other way, that is a bug to report, not something to work around.

## The coordinates

- **Field:** the origin (0, 0) is the corner of the **blue** alliance wall on the right of a blue driver. **+X points from the blue wall toward the red wall.** **+Y points to the left of a blue driver.** The field is about 651 in long (X) and 318 in wide (Y). A heading of 0 means the robot faces the red wall; **turning left (counter-clockwise, seen from above) makes the heading larger.** 270 and -90 are the same heading.
- **Robot:** **x is forward, y is left, and turning left is positive.**
- **Turret:** **0 is straight forward, positive turns the turret left** (counter-clockwise, seen from above), negative turns it right. The turret can't turn through the back: its range is about -178 to +170.

## Before you start: three questions

Answer these with the drive team and the people who built the robot before the first session, and write the answers here. Show them to the mentor. The tests that need them say so.

**Q1. Swerve wheel direction for calibration (used in T3).** When the team calibrates the swerve modules with all wheels pointing straight forward, which way does each wheel's bevel gear face (toward the robot's left side, its right side, or the center)? Is it the same for all four modules?

Answer: \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_

**Q2. Driver A button (used in T11).** In the code, the driver's **A** button does nothing: its intake toggle is turned off (commented out), and the intake runs from the driver's left trigger only. Is that how the driver uses the robot now, or should A toggle the intake?

Answer: \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_

**Q3. What moves at the start of Auto (used in T8).** T8 reads the start pose by starting **Rebuilt Auto** with a 10 second start delay and disabling within 5 seconds, before the robot drives. In the first seconds of Rebuilt Auto, before the start delay ends, does anything on the robot move (for example the shooter tilts zero-calibrating, the turret, the intake)? And what start delay does the drive team normally use, so you can set it back after T8?

Answer: what moves \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_ ; normal start delay \_\_\_\_\_\_ s

## How to use this plan

- **Do the tests in order.** Later tests rely on earlier ones (for example, driving relies on the gyro and the swerve calibration, vision relies on the turret, and shooting relies on odometry and vision).
- **One person drives, one records.** The recorder fills in the results sheet as you go: Pass, Fail or Not run, plus notes.
- **On a failure:** write down what you saw, keep the robot as it is if you can, and save the trace log. Then move on to the next test unless the failure makes it unsafe or impossible.
- **Save the logs.** The robot writes a trace log (`.log`) and a data log (`.wpilog`) for every enabled mode (Auto, TeleOp, Test). They are in the `trc492/tracelogs` folder: `/u/trc492/tracelogs` on the USB stick, or `/home/lvuser/trc492/tracelogs` if no USB stick is plugged in. A log is closed and renamed when the robot goes back to Disabled, so **disable the robot before you look for the log of a run**. The name starts with the date and time the mode started and ends with the mode, e.g. `..._TELEOP_MODE.log`. Copy all logs of the session (both kinds) and give them to the mentor. Note the trace log file name next to the test in the results sheet.
- **Look for \_ERR and \_FATAL lines.** Unless a step says to expect one, any \_ERR or \_FATAL line in a trace log, or an exception in the Driver Station console, is a failure to report.
- **Safety:** keep hands clear of the robot whenever it is enabled. Several tests move the robot or the turret by themselves (T3, T5, T6, T9, T10): stay out of the robot's path and keep a hand on the Driver Station's disable key (Enter) or the E-stop (space bar). **If anything moves the wrong way, disable first, then write it down.**

## Setup

1. **Get the code.** In GitHub Desktop, pull the latest Frc2026Rebuilt code on the **libport** branch, including the trclib and frclib submodules. If you aren't sure the submodules updated, ask the mentor to check them.
2. **Build and deploy** with WPILib VS Code (Deploy Robot Code). The build must finish with no errors.
3. **Delete the old steer calibration file** before the first enable: with the mentor, remove `SteerZeroCalibration.txt` from the `trc492` folder on the RoboRIO (`/u/trc492` or `/home/lvuser/trc492`). The new code reads this file at startup, and the old one may hold wrong values. T3 writes a new one.
4. **Check RobotParams.Preferences** (in `RobotParams.java`) is as committed. If a step tells you to change something there, change it back afterwards and don't commit the change.
5. **Battery:** bring at least two fully charged batteries (12.8 V or more at rest). Swap when the resting voltage drops below 12.0 V.
6. **Driver Station:** both Xbox controllers plugged in: the driver controller on port 0 and the operator controller on port 1 (as configured in `RobotParams.HwConfig`). Check the laptop clock is correct; log names use the robot's clock, which the Driver Station sets.
7. **Dashboard:** open the dashboard (Elastic, with the team layout `elastic-layout.json`). Several tests read values there, mainly `DriveBase/RobotPose`, `Shooter/TurretPos` and the `Vision/` entries. Turn on `Preferences/DriveBaseStatus`, `Preferences/VisionStatus` and `Shooter/ShowStatus` so they update. The values update while the robot is enabled.
8. **AdvantageScope** (for T12): install it on the laptop (it comes with the WPILib installer, or get it from its GitHub releases page).
9. **Field:** use the practice field with the AprilTags in place. Bring a tape measure, tape to mark a start position, and a measured 48 in line along the field length (X) and one across it (Y). Mark the blue-wall origin corner so you can measure poses from it.

## Tests

### T1. Boot and logs

1. Power on the robot and wait for the Driver Station to show Robot Code (green).
2. Watch the Driver Station console during boot: no exceptions or stack traces.
3. Enable **Teleop** for 10 seconds without touching the controls, then disable.
4. Find the new trace log and data log (see How to use this plan).

Pass: no exceptions; one `.log` and one `.wpilog` with the same name (only the extension differs), the name ends with `TELEOP_MODE` and starts with the time you enabled (within a minute); no \_ERR or \_FATAL lines.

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

The driver controller setup changed in the code (stick and trigger directions), so check every direction, slowly at first. Start in robot-oriented driving.

1. Robot on the floor in open space. Enable **Teleop**.
2. If the robot starts field-oriented, press **LeftBumper + B** (driver) to switch to robot-oriented. The trace log says "Setting Mode to: Robot".
3. Check the driving directions with the drive mode the driver uses:
   - Left stick up: the robot drives **forward**.
   - Stick for strafing to the left: the robot strafes **left**.
   - Turn control to the left (stick left or left trigger, depending on the drive mode): the robot turns **left**.
4. Press **LeftBumper + B** again for field-oriented. Point the robot away from you, press **B** (without LeftBumper) to reset the field forward heading, then turn the robot 90 deg to the left and push the left stick up. The robot still drives **away from you** (the same field direction as before you turned it).
5. **Slow drive:** hold **RightBumper**: the robot drives slower; release: normal speed.
6. **X-mode:** stop the robot, press **LeftBumper + X**. The wheels form an X and the robot resists being pushed. Now move any drive stick: X-mode ends and the robot drives normally right away.
7. **Heading lock** (on Blue alliance in the dashboard's `Auto/Alliance`, or with the FMS): press driver **DpadUp**: the robot turns to face the red wall (heading 0). **DpadDown**: it faces the blue wall (180). **DpadLeft**: it turns to face the left side of the field as a blue driver sees it (+90). **DpadRight**: the right side (-90). Moving the turn control cancels the lock.
8. Disable.

Pass: every step moves the way described; no \_ERR lines.

### T5. Odometry and drive commands

1. Place the robot on a taped start mark facing along the measured 48 in X line, pointing toward the red wall. In Test mode, choose **Subsystems Test** and enable. Write down `DriveBase/RobotPose`.
2. Drive slowly forward 48 in along the tape and stop. **x grows by 48** (within 1 in), y stays the same (within 1 in).
3. Strafe left about 24 in and stop. **y grows** by the distance you strafed.
4. Turn in place a quarter turn left: the **heading grows by about 90**. Turn back. Disable.
5. Put the robot back on the start mark. Choose **X Timed Drive**, set `Test/DrivePower` to 0.3 and `Test/DriveTime` to 1.0, and enable. The robot drives **forward** for 1 second.
6. Choose **Y Timed Drive** with the same settings: the robot drives **left** for 1 second.
7. Put the robot back. Choose **PID Drive**, set `Test/XTarget` to 4 (feet), `Test/YTarget` to 0, `Test/TurnTarget` to 0, `Test/DrivePower` to 0.5, and enable. The robot drives **48 in forward** and stops. Disable, put it back, and repeat with `Test/XTarget` 0, `Test/YTarget` 2: the robot drives **24 in to the left**. Then `Test/YTarget` 0, `Test/TurnTarget` 90: it turns **left** 90 deg.

Pass: steps 2 to 7 move with the signs and within the limits described (PID drives within 2 in and 3 deg of the target).

### T6. Turret direction and limits

The turret angle is now counter-clockwise positive: 0 is forward, positive is left. **Do this test with the mentor**, keep a hand on the disable key, and disable at once if the turret drives toward its hard stop at the back and keeps pushing.

The turret reads its absolute encoder when the robot code starts, so the first steps restart the code with the turret at known angles.

1. Robot disabled. Turn the turret by hand to face **straight forward**, then restart the robot code (Driver Station: Restart Robot Code) and wait for Robot Code. In Test mode, choose **Subsystems Test**, enable with nobody on the controls: `Shooter/TurretPos` reads about **0**. Disable.
2. Repeat step 1 with the turret turned by hand about 90 deg to the **left**: about **+90**. Then about 90 deg to the right: about **-90**. Turn it back to forward and restart the code once more.
3. In Test mode, choose **Tune Subsystem**, set `Test/SubsystemName` to `Shooter.TurretMotor`, and enable. Press operator **DpadUp** a few times: the turret steps to the next preset to the **left** each time (45, 90, 135). Press **DpadDown**: it steps back to the right (90, 45, 0, -45, ...). Stop before the last preset on each side and watch it closely when you go there: it must stop short of the hard stop at the back (about +170 on the left side, about -178 on the right side).
4. Disable, then enable **Teleop**. Push the operator **right stick to the right**: the turret turns **right**. Left: it turns left. Push it all the way toward the back on each side: the turret stops at its limit and doesn't hit the hard stop.
5. Disable.

Pass: every reading and move is as described; the turret never drives into the hard stop; no \_ERR about the turret.

### T7. Vision

The camera mounting positions were converted to the new coordinates without measuring again. The cameras ride on the turret, so check them with the turret at different angles.

1. Place the robot at a measured spot on the field where the shooter cameras see AprilTags, facing the red wall (heading 0). Measure the robot center's x and y from the origin corner.
2. In Test mode, choose **Vision Test** and enable. On the dashboard, `Vision/LeftShooter` and `Vision/RightShooter` show the AprilTag ID, the target pose and the robot pose.
3. Each camera's **robotPose** is within 3 in and 3 deg of the measured pose, and both cameras agree.
4. Turn the turret (operator right stick in Teleop, or Tune Subsystem presets as in T6) to +45 and then to -45 while a camera still sees a tag. The robot pose from vision stays the same (within 3 in, 3 deg).
5. Turn the robot by hand to about heading 90 (facing left) and check again.
6. If `Vision/Relocalize` is on, check that `DriveBase/RobotPose` jumps to the vision pose when a tag is seen.

Pass: vision robot poses match the measured poses within the limits at every turret angle. If they are off in a consistent way (for example, the pose is always too far forward, or the heading is off by the turret angle), write down the numbers: they tell the mentor which camera setting is wrong.

### T8. Start positions and alliance

The start poses and the Red alliance conversion were rewritten for the new coordinates.

The Auto sets the start pose when it starts, then waits for the start delay before it moves. With a long start delay you can read the start pose and disable before the robot moves.

1. Robot on the floor with room around it. On the dashboard, set `Auto/Alliance` to **Blue**, `Auto/Strategy` to **Rebuilt Auto**, `Auto/StartDelay` to **10**, and `Auto/StartPos` to **Start Position Outpost**. Enable **Autonomous**, read `DriveBase/RobotPose`, and **disable within 5 seconds**. Only the parts you listed in **Q3** may move; the robot must not drive. The pose is about **(167.7, 17.2, 90)**.
2. Repeat for **Start Position Center**: about **(145.5, 158.8, 180)** (or -180). **Start Position Depot**: about **(167.7, 300.5, -90)** (or 270).
3. Repeat all three with `Auto/Alliance` set to **Red** (no FMS attached): Outpost about **(483.5, 300.5, -90)**, Center about **(505.7, 158.8, 0)**, Depot about **(483.5, 17.2, 90)**.
4. For one Blue and one Red start position, place the robot there on the field and run **Vision Test**: the vision robot pose matches the start pose.
5. Set `Auto/StartDelay` back to the normal start delay from **Q3**.

Pass: every pose as listed (within 0.5); the poses on the field match vision.

### T9. Shooter and field zones

The shooter's field zones (where it aims at the hub, where it passes back, where it stops feeding) now use the new X and Y.

1. Enable **Teleop** on Blue alliance with the robot in the blue alliance zone. Press driver **Start** to turn on goal tracking: the turret turns to aim at the blue hub and the shooters spin up. Drive slowly around the alliance zone: the turret keeps aiming at the hub.
2. Shoot a few balls (driver right trigger for auto shoot): they go into the hub.
3. Drive slowly across the field toward the red wall, through the neutral zone, staying on one side of the hub, then come back on the other side. In the trace log, the "AlliancHub" and "PassingBack" lines show `fieldLengthZone` and `fieldWidthZone`. **fieldLengthZone** goes 0, 1, 2, ... as x grows (toward red). **fieldWidthZone** is 0 or 1 on the right side of the field as a blue driver sees it (small y) and 2 or 3 on the left side (large y).
4. In the neutral zone, check the turret aims at the passing target on the same side of the field as the robot (it must not aim across the field).
5. Repeat steps 1 to 4 on **Red** alliance (start in the red alliance zone; zones count the same way along x).
6. Disable.

Pass: aiming and shooting work on both alliances; the zones change in the order described; the passing target is on the robot's side of the field.

### T10. Full Auto runs

Every path was converted to the new coordinates. **Run each Auto first with nothing in the robot's way and a person on the disable key**, and stop at once if it heads somewhere unexpected.

1. Blue alliance, start position and options as the drive team uses them in a match. Run **DCMP Auto**. The robot follows its usual path and scores.
2. Run **Rebuilt Auto** and **Disrupt Auto** the same way.
3. Run one Auto on **Red** alliance.
4. Watch each run for: the robot drives toward the right places, the turret aims at the hub, shots go in, and the climb (if chosen) lines up.

Pass: each Auto runs its usual path on both alliances, with no wrong turns or wrong-side moves; no \_ERR lines. Note the trace log of each run.

### T11. Intake, climber, LEDs

1. Enable **Teleop**. Driver **left trigger**: the intake runs as before (hold or toggle, per the driver profile). Driver **A** does nothing (see **Q2**); if your Q2 answer says it should toggle the intake, write that in the notes.
2. Operator **DpadUp / DpadDown**: the climber extends / retracts (with LeftBumper: auto climb on the depot / outpost side; only with the mentor, on the real tower). Operator trigger moves the climber by hand.
3. Operator **X** (hold): unjam (shooters, transfers and feeder reverse). Release: they stop.
4. LEDs: they show the drive orientation when you switch it (T4) and the AprilTag found state when a camera sees a tag (T7).
5. Disable.

Pass: everything works as before the port.

### T12. Data log in AdvantageScope

Every enabled mode now also writes a data log next to its trace log, with the same name and the extension `.wpilog` (`RobotParams.Preferences.useDataLog`, on by default). It holds the robot's numbers over time: robot pose, shooter speeds, tilts, turret, feeder, intake and climber. AdvantageScope graphs it and replays the robot on the field. (WPILib's own log, with all dashboard values, is still written to `/home/lvuser/logs` or the USB stick's `logs` folder.)

1. Run **Teleop**: drive around the field for about a minute, aim and shoot a few balls, run the intake. Disable.
2. Find the new `.wpilog` in the tracelogs folder. Its name must match the trace log's name except for the extension.
3. Open it in AdvantageScope.
   - **Field:** open a 2D Field tab (2026 field) and add `DriveBase/pose`. The robot must move on the field the way it really drove, starting where it started. Play it back with the timeline.
   - **Graphs:** open a Line Graph tab. Add `Shooter/leftRpm` and `Shooter/leftTargetRpm` (and the right ones): the rpm dips at each shot and recovers. Add `Shooter/turret` and `Shooter/turretTarget` (deg) and `Intake/current` (A).
   - **Trace log match:** put the timeline cursor on one shot, read `modeTime` at that moment, and find the trace log lines near that time. They should describe that shot.
4. Open the `.wpilog` of a T10 Auto run and add `DriveBase/targetPose` to the 2D Field tab: it shows as a second robot, the path target the robot drives toward.

Pass: the `.wpilog` exists with the trace log's name; the robot replays its real path on the field; the graphs show the values; `modeTime` leads to the matching trace log lines; the target shows during the Auto path.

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
| T8. Start positions and alliance |  |  |  |  |
| T9. Shooter and field zones |  |  |  |  |
| T10. Full Auto runs |  |  |  |  |
| T11. Intake, climber, LEDs |  |  |  |  |
| T12. Data log in AdvantageScope |  |  |  |  |

T3 also: the steer zeros from the trace log line "Steer zeros saved and applied": \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_
