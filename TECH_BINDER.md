# FRC Team 492, Titan Robotics Club: 2026 REBUILT Robot Tech Binder

**Code version:** `Offseason` branch, commit `a53c906` (December 2026)
**Source:** https://github.com/trc492/Frc2026Rebuilt

Everything here comes from the robot code. Mechanical details, photos and awards are not in the code; see [To be filled in](#to-be-filled-in).

## Contents

1. [Robot at a glance](#1-robot-at-a-glance)
2. [Outreach talking points](#2-outreach-talking-points)
3. [Controller mappings](#3-controller-mappings)
4. [Driver feedback: lights, rumble, dashboard](#4-driver-feedback-lights-rumble-dashboard)
5. [Autonomous](#5-autonomous)
6. [Subsystems](#6-subsystems)
7. [Sensors and vision](#7-sensors-and-vision)
8. [Electrical: CAN IDs and ports](#8-electrical-can-ids-and-ports)
9. [Software](#9-software)
10. [Pit and pre-match checklist](#10-pit-and-pre-match-checklist)
11. [Test mode](#11-test-mode)

---

## 1. Robot at a glance

| | |
|---|---|
| **Team** | FRC 492, Titan Robotics Club |
| **Game** | 2026 FIRST Robotics Competition, REBUILT |
| **Drivetrain** | 4-module swerve (drives in any direction while rotating) |
| **Configured top speed** | 175 in/s (about 14.6 ft/s) |
| **Frame size used in code** | 34 in x 34 in |
| **Scoring** | Two side-by-side flywheel shooters on one rotating turret, each with its own adjustable hood |
| **Collecting** | Roller intake |
| **Climbing** | Single-motor telescoping climber |
| **Vision** | Two cameras running PhotonVision, reading AprilTags |
| **Lights** | 209-LED addressable strip |
| **Language** | Java 17, WPILib 2026 |
| **Events in the logs** | Bonney Lake District (March), Sammamish District (March), Pacific Northwest District Championship in Cheney (April) |

## 2. Outreach talking points

Plain-language explanations for judges, sponsors and visitors.

- **It can drive any direction.** Each of the four wheels steers on its own, so the robot can slide sideways or spin while moving. This is called *swerve drive*.
- **The driver steers relative to the field.** Pushing the stick away from you moves the robot away from you, whichever way it is facing. A gyro makes this work.
- **It aims for itself.** The robot keeps track of where it is on the field, then turns the turret, tilts the hoods and sets the wheel speed for the distance to the goal.
- **It can shoot while moving.** The software corrects the aim for the robot's own motion, so balls still land while the driver is moving.
- **It uses cameras to know where it is.** The cameras read AprilTags (square barcode-like markers on the field) to correct the robot's position estimate.
- **It passes when it is far away.** Outside its alliance zone, auto-shoot sends fuel back toward the team's side instead of aiming at the hub.
- **It drives itself for the first 20 seconds.** In autonomous it follows planned paths, collects fuel and shoots with no driver input.
- **It tells the drivers what's happening.** Light colors show the robot's state, and the controllers buzz shortly before the team's hub turns on.

### A simple "how a shot works" explanation

1. The driver holds the shoot trigger.
2. The robot works out the distance and direction to the goal.
3. The turret turns, the hoods tilt and the flywheels spin up.
4. Once ready, the feeder and transfer rollers push fuel into the shooters.
5. Releasing the trigger stops everything.

## 3. Controller mappings

Two Xbox controllers: **driver on USB port 0**, **operator on USB port 1**.

"LB" is the left bumper. On both controllers, holding LB changes what some buttons do.

### 3.1 Driver controller

| Control | Action | While holding LB |
|---|---|---|
| Left stick | Drive (any direction) | |
| Right stick, left/right | Rotate | |
| **Left trigger (LT)** | Run intake (behavior depends on driver profile, below) | |
| **Right trigger (RT)**, hold | Auto-shoot, with slow driving | **Manual shot** (fixed hub preset) |
| **Right bumper (RB)**, hold | Slow mode | |
| **LB**, hold | Alternate function | |
| **A** | Not assigned | |
| **B** | Reset "forward" to the current facing direction | Switch between field-oriented and robot-oriented driving |
| **X** | Turtle mode (retract climber, lower hoods) | X-lock the wheels to resist being pushed |
| **Y** | Not assigned | |
| D-pad up | Turn to face away from your driver station | |
| D-pad down | Turn to face toward your driver station | |
| D-pad left | Turn to face left | |
| D-pad right | Turn to face right | |
| **Start** | Toggle pre-aim and pre-spin | |
| **Back** | Cancel everything and re-zero mechanisms | |

Notes:

- Rotating with the right stick cancels a D-pad turn.
- X-lock holds until you move a stick.
- Sticks ignore movement under 15% and use a curve for finer control at low speed.

**Speed settings** (adjustable on the dashboard):

| | Drive | Turn |
|---|---|---|
| Normal | 100% | 75% |
| Slow (RB or auto-shoot) | 20% | 20% |

**Driver profiles** (dashboard `TeleOp/Driver`):

| Profile | Left trigger behavior |
|---|---|
| **Wynston** (default) | Hold to run the intake, release to stop |
| **Andrew** | Each press toggles the intake on or off |

### 3.2 Operator controller

| Control | Action | While holding LB |
|---|---|---|
| Right stick, left/right | Aim turret | Manual override, ignores soft limits |
| Left stick, up/down | Tilt both hoods | Manual override, ignores soft limits |
| Right trigger / left trigger | Climber up / down | Manual override, ignores soft limits |
| **A** | Toggle intake | |
| **B** | Toggle pre-aim and pre-spin | |
| **X**, hold | Unjam: run shooters, transfers and feeder backward | |
| **Y**, hold | Auto-shoot (no slow driving) | Manual shot (fixed hub preset) |
| **LB**, hold | Alternate function | |
| **RB** | Turtle mode | |
| D-pad up | Extend climber | Auto-climb, depot side |
| D-pad down | Retract climber | Auto-climb, outpost side |
| D-pad left, hold | Feeder backward | Feeder forward |
| D-pad right, hold | Transfers forward (intake) | Transfers backward (eject) |
| **Start** | Cancel everything | |
| **Back** | Cancel everything and re-zero mechanisms | |

**Start differs between controllers:** driver Start toggles pre-aim, operator Start cancels everything.

**Manual override caution:** with LB held, the turret, hoods and climber can be driven past their normal limits.

### 3.3 Shooting modes

| Mode | How | What it does |
|---|---|---|
| **Auto-shoot** | Driver RT or operator Y | Aims turret, hoods and flywheels automatically, then feeds |
| **Manual shot** | LB + driver RT, or LB + operator Y | Fixed preset: 4100 RPM, 18° hood, tuned for 56 in from the hub. **Does not move the turret**, so aim it with the operator's right stick |
| **Pre-aim** | Driver Start or operator B | Turret tracks and flywheels spin up ahead of time for a faster shot |

## 4. Driver feedback: lights, rumble, dashboard

### LED colors

Higher rows override lower ones.

| Lights | Meaning |
|---|---|
| Green color waves | Robot disabled |
| Blinking magenta | Intake running |
| Solid green | Camera sees an AprilTag |
| Solid cyan | Field-oriented driving |
| Solid white | Robot-oriented driving |

### Controller rumble and hub shifts

Teleop is 140 seconds, split into shifts in which the two alliances' hubs take turns being active. The end game has both active.

| Window (seconds into teleop) | Period |
|---|---|
| 0 to 10 | Opening period |
| 10 to 35 | Shift 1 |
| 35 to 60 | Shift 2 |
| 60 to 85 | Shift 3 |
| 85 to 110 | Shift 4 |
| 110 to 140 | End game |

- Both controllers rumble **2 seconds before your hub becomes active again**.
- The dashboard shows time left in the shift (`TeleOp/ShiftTimeLeft`) and which alliance is active (`TeleOp/CurrentShift`, on means red).
- Which hub goes inactive first comes from the field's game message.

## 5. Autonomous

Autonomous lasts 20 seconds. Choose options on the dashboard under `Auto/`, **then switch `Auto/ChoicesSubmit` on**. The robot only reads the choices when this is submitted.

### 5.1 Routines

| Routine | What it does |
|---|---|
| **Bordie Auto** (default) | Sweeps the neutral zone for fuel, returns and shoots, does a second pickup pass near the hub, shoots again. With type "Center", collects from the depot and shoots, with an optional climb |
| **DCMP Auto** | Same overall shape as Bordie Auto, with shallower sweep paths. Type "Trench" or "Bump" picks the second-pass path |
| **Disrupt Auto** | Drives deep into the neutral zone, X-locks for 5 seconds to get in the way, then intakes on the way back and shoots. Optional climb |
| **Rebuilt Auto** | Configurable: depot or outpost pickup, neutral zone pickup, optional climb |
| Pure Pursuit / PID / Timed Drive | Simple driving routines for testing |
| Do Nothing | Stays still |

### 5.2 Dashboard options

| Option | Choices (default first) | Used by |
|---|---|---|
| Alliance | Blue, Red (the field system overrides this at events) | All |
| Start position | Outpost, Center, Depot | All |
| Start delay | 0 seconds | All |
| Type | Trench, Bump, Center | Bordie, DCMP |
| Climb | Off | All four match routines |
| Depot / Outpost / Neutral zone pickup | Off / Off / On | Rebuilt |
| Move to (from center start) | None, Outpost, Depot | Rebuilt |
| Pass back | None, Hoard, Pass Back | Rebuilt |
| Climb side | Depot, Outpost | Rebuilt |

Paths are written for the blue side and converted automatically for red.

## 6. Subsystems

### 6.1 Swerve drive

| Item | Value |
|---|---|
| Drive and steer motors | 8 TalonFX-controlled motors (FOC enabled) |
| Steering sensors | 4 CTRE CANcoders |
| Gyro | CTRE Pigeon 2 |
| Wheel diameter | 3.89 in |
| Drive gear ratio | 5.51 : 1 |
| Steering gear ratio | 13.33 : 1 |
| Wheelbase | 22.25 in x 22.25 in |
| Drive current limit | 40 A |

Path following uses pure pursuit: the robot chases a point a short way ahead on a planned line.

### 6.2 Shooter

| Part | Motors | Details |
|---|---|---|
| Flywheels (left and right) | 2 TalonFX per side | 6000 RPM maximum, closed-loop speed control |
| Hoods (left and right) | 1 SPARK MAX per side | 17° to 47° |
| Turret (shared) | 1 SPARK MAX | -170° to +178°, absolute encoder |
| Transfers (left and right) | 1 SPARK MAX per side | Move fuel into each shooter |
| Feeder (shared) | 1 SPARK MAX | Moves fuel toward the transfers |

**Hub shot table** (the robot interpolates between points; distance is measured to the hub center):

| Distance (in) | Flywheel RPM | Hood angle |
|---|---|---|
| 56 | 4100 | 18° |
| 80 | 4250 | 20° |
| 104 | 4600 | 22° |
| 128 | 4900 | 24° |
| 152 | 5200 | 26° |
| 176 | 5400 | 28° |
| 200 | 5650 | 30° |
| 220 | 5850 | 32° |

Passing uses a separate table from 190 to 420 in, at 4300 to 7500 RPM. Feeding pauses when the robot is behind the hub or in a trench, where a pass would be blocked.

### 6.3 Intake

| Item | Value |
|---|---|
| Motor | 1 TalonFX |
| Power | 70% in teleop, 90% in autonomous |
| Current limits | 40 A supply, 100 A stator |

Running the intake also deploys the hopper. There is no powered deploy control in the current code.

### 6.4 Climber

| Item | Value |
|---|---|
| Motor | 1 SPARK MAX |
| Travel | 18.1 in (retracted) to 25.4 in (extended) |
| Power limit | 50% |

**Auto-climb** drives to the chosen side of the tower, extends, lines up and pulls up.

## 7. Sensors and vision

- **Cameras:** `OV9782_LeftShooter` and `OV9782_RightShooter`, 640 x 480, running PhotonVision. They turn with the turret, and the software accounts for the turret angle.
- **Position tracking:** wheel and gyro odometry, corrected by AprilTag sightings.
- **Homing:** hoods and climber are zeroed by moving gently to their end stop and detecting the stall. The turret has an absolute encoder, so it does not need homing.

## 8. Electrical: CAN IDs and ports

The swerve motors, CANcoders and Pigeon 2 are on the CANivore bus `2026_CANivore`. Colors are the labels noted in the code.

### Swerve

| Module | Color | Drive ID | Steer ID | Encoder ID |
|---|---|---|---|---|
| Front left | Orange | 3 | 13 | 23 |
| Front right | Yellow | 4 | 14 | 24 |
| Back left | Green | 5 | 15 | 25 |
| Back right | Blue | 6 | 16 | 26 |

Pigeon 2: ID 10.

### Mechanisms

| Device | ID | Color |
|---|---|---|
| Left shooter, primary / follower | 7 / 8 | Purple / Gray |
| Left hood | 9 | White |
| Left transfer | 37 | Purple |
| Right shooter, primary / follower | 27 / 28 | Purple / Gray |
| Right hood | 29 | White |
| Right transfer | 38 | Gray |
| Turret motor | 39 | White |
| Turret absolute encoder | 58 | Gray |
| Feeder | 47 | Purple |
| Intake | 48 | Gray |
| Climber | 57 | Purple |

LED strip: PWM port 0.

## 9. Software

### Structure

| Folder or file | Contents |
|---|---|
| `teamcode/RobotParams.java` | Feature switches, CAN IDs, field positions, auto paths |
| `teamcode/Robot.java` | Creates everything and holds shared robot behavior |
| `teamcode/FrcTeleOp.java` | Controller mappings |
| `teamcode/FrcAuto.java` | Auto selection menus |
| `teamcode/autocommands/` | The autonomous routines (step-by-step state machines) |
| `teamcode/autotasks/` | Auto-shoot, auto-climb, auto-pickup (auto-pickup is switched off) |
| `teamcode/subsystems/` | Drive base, shooter, intake, climber |
| `teamcode/vision/`, `teamcode/indicators/` | Cameras and LEDs |
| `trclib/`, `frclib/` | The team's reusable robot libraries (git submodules) |

All paths are under `src/main/java/`.

### Libraries

WPILib (GradleRIO 2026.2.1), CTRE Phoenix 6 and 5, REVLib, ReduxLib, PhotonLib, Studica, Playing With Fusion, AdvantageKit (dependency file present), Apache Commons Math.

### Build and deploy

```bash
git clone --recurse-submodules -b Offseason https://github.com/trc492/Frc2026Rebuilt
./gradlew build
./gradlew deploy
```

Deploying needs a connection to the robot. The team number (492) is read from `.wpilib/wpilib_preferences.json`.

## 10. Pit and pre-match checklist

1. Charged battery installed and secured.
2. Driver controller on port 0, operator controller on port 1.
3. Select the driver profile (`TeleOp/Driver`).
4. Select alliance, auto routine, start position and options.
5. **Switch `Auto/ChoicesSubmit` on** and check the printed choices on the dashboard.
6. Place the robot at the matching start position.
7. Confirm LEDs show the disabled pattern and cameras are connected.
8. Keep clear of the turret, hoods and climber when enabling. The hoods and climber home themselves the first time after power-up, and the turret moves to aim.

## 11. Test mode

Select a test on the dashboard. Controllers behave as in teleop except as noted.

| Test | Use |
|---|---|
| Subsystems Test (default) | Run mechanisms with the normal controls |
| Drive Speed / Drive Motors Test | Check drivetrain performance and motors |
| X / Y Timed Drive, Pure Pursuit Drive, PID Drive | Check driving accuracy |
| Tune Drive PID | Driver Start drives to the target and back |
| Tune Subsystem | Operator A runs the selected motor, D-pad up/down steps through positions, Start applies dashboard tuning values, LB + Start loads the current values |
| Tune Shoot Table | Operator A applies dashboard RPM and hood angle, hold B to feed |
| Vision Test | Show what the cameras detect |
| Swerve Calibration | Set the steering zero positions |
| Live Window | WPILib's built-in device view |

## To be filled in

These are not in the code, so the team needs to add them:

- [ ] Robot name
- [ ] Photos of the robot and each mechanism
- [ ] Weight and dimensions with bumpers
- [ ] Mechanical design: frame, materials, intake, hopper, climber and turret construction
- [ ] Exact motor models and swerve module model
- [ ] Fuel capacity and shooting rate
- [ ] Event results, rankings and awards
- [ ] Controller diagram graphic for the pit display
- [ ] Design decisions and lessons learned
- [ ] Sponsors, mentors and outreach activities
