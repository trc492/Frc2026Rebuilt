# PathingLib architecture proposal

Status: proposal, December 30, 2026. No code is written yet, and nothing here has been compiled or tested. The findings
come from reading `trclib`, `frclib`, `teamcode` and the 2027 source of WPILib, PathPlanner and Choreo. "The PathPlanner
rewrite" is its open, unreleased [pull request 1193](https://github.com/mjansen4857/pathplanner/pull/1193), as of
December 28.

## 1. Summary

PathingLib adds planned paths (Choreo) and paths made during the match (PathPlanner) to our robots, without replacing
the code we already have.

**The main idea: Choreo for paths planned before the match, PathPlanner for paths made during it, and one outlet to the
drive base.** Each calculates a velocity in its own way. Only the active one is asked, and only PathingLib's drive
output sends it to the robot, so they can't fight over the drive base.

- It is a contributed package, `pathinglib`, next to `trclib` and `frclib`. Neither of those changes.
- It uses our events, state machines, ownership, odometry and drive base. It doesn't use WPILib commands.
- `TrcPurePursuitDrive`, `TrcPidDrive` and the existing autos stay as they are.
- It works with the 2026 blue wall origin and the 2027 field center origin.
- It is turned on by a switch in `RobotParams.Preferences`. With the switch off, the robot works as it does today.

### Which tool does what

| Scenario | Path from | Driven by | Why |
| --- | --- | --- | --- |
| Planned auto, known places | Choreo `.traj` file | `ChoreoDriver` | Fastest route, made before the match |
| Game piece found by vision | PathPlanner | `PathPlannerDriver` | A Choreo path can't change in the match |
| Pushed off a Choreo path, a little | Same Choreo path | `ChoreoDriver` | The schedule waits for the robot |
| Pushed off a Choreo path, far | PathPlanner, then Choreo | Each drives its own part | Rejoins ahead (section 8) |
| TeleOp button to a scoring place | PathPlanner | `PathPlannerDriver` | The robot can start from anywhere |

PathPlanner paths are requested with `pathfindToPose`, or `interruptWith` during a Choreo path (section 4). These are
PathingLib's own methods.

PathPlanner's `AutoBuilder` isn't used, not even to follow Choreo paths. It needs WPILib commands, and it would be a
second way to command the drive base. The follower of the PathPlanner rewrite also decides the speed itself, so Choreo's
timing would be lost.

## 2. What stays ours

Choreo and PathPlanner normally come with their own way to run a robot. We take only the part that we don't have.

| Job | Who does it | Why |
| --- | --- | --- |
| Fast paths made on a PC | Choreo | We have nothing like it |
| Finding a way around obstacles, and driving it | PathPlanner | We have nothing like it |
| Sequencing | `TrcStateMachine`, `TrcAutoTask`, `TrcEvent` | All our autos and auto tasks use them |
| Robot position | `TrcDriveBase` odometry and `TrcVisionLocalizer` | Two pose estimators would disagree |
| Wheel control | `TrcDriveBase.holonomicDrive` | It has our velocity control and encoder fault handling |
| Ownership | `TrcExclusiveSubsystem` | It already keeps the driver's sticks out of an auto task |
| Following a Choreo path on schedule | PathingLib, new | Pure Pursuit follows points, not a time schedule |

Two features of today's autos need an equivalent, because the autos depend on them:

- **Limiting the speed.** `teamcode` gives a path its power limits with `PathParams.setOutputLimits`, and changes them
  in the middle of a path with `setCurrentOutputLimits` (12 calls of each). Capping the power of a timed path would
  make the robot fall behind. PathingLib slows the schedule instead (section 6).
- **Doing something at a waypoint.** Pure Pursuit has a waypoint callback (`PathParams.setWaypointCallback`). Choreo and
  PathPlanner paths both have named events, and PathingLib passes them on.

## 3. Architecture

```mermaid
flowchart TD
    SM["Auto or TeleOp state machine"] -->|request, event, timeout| MGR["PathingMgr<br/>picks the active driver"]
    MGR -->|planned path| CD["ChoreoDriver<br/>follows a time schedule"]
    MGR -->|target pose| PD["PathPlannerDriver<br/>finds a way and drives it"]
    CD -->|velocity| OUT["DriveOutput<br/>asks only the active driver"]
    PD -->|velocity| OUT
    OUT -->|holonomicDrive| DB["TrcDriveBase"]
    DB -->|position, velocity| OUT
```

| Class | Job |
| --- | --- |
| `PathingMgr` | The public API. Extends `TrcAutoTask`. Holds the state, ownership, timeout and result |
| `DriveOutput` | Asks the active driver for a velocity each loop. The only class that calls the drive base |
| `PathDriver` | Interface: robot position and velocity in, wanted velocity or "done" out |
| `ChoreoDriver` | Follows a Choreo path on its time schedule |
| `ChoreoLoader` | Reads Choreo `.traj` files at boot |
| `PathPlannerDriver` | Wraps PathPlanner's search and follower. The only class that imports PathPlanner |
| `FieldFrame` | The only class that converts coordinates |
| `ResumePoint` | Remembers where an interrupted path stopped |

Another planner, for example our own from project 1 in `PROJECTS.md`, is one more `PathDriver`.

### Threads

| Work | Thread |
| --- | --- |
| Requests, states, events | Main robot thread, 10 ms (`POST_PERIODIC_TASK`) |
| The active driver and `DriveOutput` | IO thread, 10 ms (`OUTPUT_TASK`), right after odometry |
| PathPlanner's search | Background, unless it is measured to be fast enough (about 1 ms) |
| Reading path files | Once at boot |

A finished path is immutable when it is handed to another thread. The active driver is changed inside one lock.

The rewrite's search blocks its caller, and its search and follower are made for one thread. So the background search
uses its own planner object, and hands over only the finished route.

The background search runs on a `TrcPeriodicThread`. The simulator can run faster than real time, and only the threads
and timers of `trclib` follow its clock. On any other thread, a search would seem to take much longer than it does.

## 4. Using it from robot code

These are sketches. The signatures are fixed during step 1. `TrcPurePursuitDrive.start` takes one `PathParams`
object with chained setters (owner, event, timeout, limits, callback). If the parameter lists below grow, PathingLib
should do the same.

```java
// Planned path.
pathingMgr.followTrajectory(owner, "LeftToNeutral", event, timeout);
// Path made now, to any pose. It doesn't matter where the pose comes from.
pathingMgr.pathfindToPose(owner, targetPose, event, timeout);
// Leave the planned path for a target, then come back to it.
ResumePoint resumePoint = pathingMgr.interruptWith(owner, fuelPose, event, timeout);
pathingMgr.resume(owner, resumePoint, event, timeout);
// At any time.
pathingMgr.cancel();
```

In a state machine it looks like our other operations:

```java
case DRIVE_TO_SCORE:
    pathingMgr.pathfindToPose(owner, scorePose, event, 5.0);
    sm.waitForEvents(State.SCORE, event);
    break;

case SCORE:
    if (pathingMgr.getResult() == PathingMgr.Result.COMPLETED)
```

- `TrcEvent` only says signaled or canceled, so `getResult` gives the reason: `COMPLETED`, `TIMED_OUT`, `CANCELED`,
  `NO_PATH`, `INVALID_TARGET`, `POSE_UNKNOWN`, `OFF_PATH`, `BUSY` or `NOT_OWNER`.
- The event is signaled on completion and timeout, like our other followers. It is canceled for everything else.
- **Every request ends its event, including a rejected one.** Otherwise a state machine would wait forever.

### Ownership rules

1. A new request while a path is active is rejected with `BUSY`. Only `interruptWith` and `cancel` can end it early.
2. The drive output always has an owner. If the caller gives none, PathingLib uses its own name, so the sticks can't
   interfere in TeleOp.
3. When changing from Choreo to PathPlanner or back, `DriveOutput` swaps them inside one lock. It holds one driver, so
   two can't drive at once.
4. Every way out stops the drive base and releases what was acquired: completed, canceled, timed out or failed.

`TrcAutoTask` has two behaviors that `PathingMgr` must handle itself:
- If it can't get the ownership, it doesn't end the caller's event.
- When it is done, it releases the ownership, even if the caller already had it before. PathingLib must release only
  what it acquired itself.

`cancelAll` already cancels every `TrcAutoTask`, so `PathingMgr` stops when a robot mode ends.

## 5. Coordinates

WPILib changed its field frame for 2027, see [its documentation][wpilib-coordinates].
Two field frames must work, because the planners, the robots and vision don't all change at the same time.

| | 2026 robot | 2027 robots |
| --- | --- | --- |
| Origin | Right corner of the blue alliance wall | Field center |
| +X | Away from the blue wall | Toward the blue wall |
| +Y | Left, seen from the blue wall | Left, seen from the red wall |
| Blue robot facing the red wall | 0 degrees | 180 degrees |
| Set by | `setOrigin(BLUE_ALLIANCE_WALL_RIGHT_SIDE)` in `Robot` | WPILib and `trclib` default |

**The rule: inside PathingLib, everything is in the robot's frame.** `FieldFrame` reads that frame from
`TrcField.getField().getOrigin()`. Each planner class states which frame it uses, and converts on the way in and out.

| Source | Origin | 2026 robot | 2027 robots |
| --- | --- | --- | --- |
| Choreo, ChoreoLib alpha 3 | Blue wall | Units only | Convert |
| PathPlanner, alpha 4.1 | Blue wall | Units only | Convert |
| PathPlanner, the rewrite | Field center | Convert | Units only, if its +X is also toward the blue wall |

- The rewrite's code doesn't say which way its +X points. WPILib's direction is likely, but this must be checked before
  it is used. If it is wrong, the robot drives to the opposite side of the field.
- If Choreo moves to the field center too, only the frame stated in `ChoreoLoader` changes.

From field center to blue wall, with field length L and width W. The WPILib documentation has the same conversion, and
it works in both directions:

```
x = L/2 - xCenter      vx = -vxCenter
y = W/2 - yCenter      vy = -vyCenter
heading = headingCenter + 180      turn rate is the same
```

Check on the 2026 field (L = 651.22, W = 317.69 inches): (200, 50, 0 degrees) from the center is
(125.61, 108.845, 180 degrees) from the blue wall.

### Is `trclib` ready for the field center?
**Yes. The field center is its default, and its code works in both frames.** The work that is left is in robot code and
vision. This was checked by reading the code and calculating one pose by hand, not by running it.

| Part | Field center | Notes |
| --- | --- | --- |
| `TrcField` | Ready | Field center by default. Tag poses follow the selected origin |
| `adjustPoseByAlliance` | Ready | Finds the center from the origin, so both frames work |
| `Params.setPoseAlliance` | Ready | RED by default, which fits the field center. This robot sets BLUE |
| Odometry, `TrcPurePursuitDrive`, `TrcPidDrive` | Ready | They work in any frame |
| Field oriented driving | Ready, needs robot code | Each robot must provide `getDriverForwardHeading` |
| Data log and simulator poses | Ready | Written in the robot's frame. Nothing records which one it is |
| `FrcPhotonVision`, one tag | Ready | Uses the tag poses of `TrcField` |
| `FrcPhotonVision`, several tags | **Not converted** | Uses the tag map on the vision computer |

What a field center robot must do:

1. Don't call `setOrigin`, and leave the pose alliance at RED, or write the poses for BLUE in the new frame.
2. Return 0 degrees for RED and 180 for BLUE from `getDriverForwardHeading`. **This is the opposite of the 2026 robot**,
   so copying that method makes the sticks work backwards.
3. Write new poses, zones and limits. The numbers in `RobotParams.Game` and `Shooter` are for the blue wall.
4. Set the start pose before driving. An unset pose is (0, 0), which is now the middle of the field, not a corner.

In AdvantageScope, choose the coordinate system of the robot that made the log: "Center/Red (Systemcore)" for a field
center robot, and the blue wall one for the 2026 robot. The Javadoc of `TrcDataLog.Pose2dEntry` names only the first.

### Vision
PhotonVision has no release for our WPILib version, so its tag map can't be assumed to use the field center. PathingLib
doesn't depend on vision and doesn't change it.

- **2026 robot:** vision, odometry and paths all use the blue wall. Nothing to convert.
- **2027 robot with a blue wall map on the vision computer:** the two kinds of vision poses are in different frames. A
  pose from one tag is already in the field center frame, and a pose from several tags is still in the blue wall frame.
  **Convert only the poses from several tags**, where `teamcode` reads them.
- Don't use `TrcVisionLocalizer.setRobotPoseConverter` for this if both kinds are used. It converts every pose, so it
  would break the ones that are already right.
- **When the vision computer has a field center map:** remove that conversion. PathingLib doesn't change.

A target pose given to PathingLib must be in the robot's frame. A pose in the wrong frame can still be a valid place on
the field, so PathingLib can't detect that mistake.

### Alliance
Paths are written for one alliance and converted once, when the alliance is known. The flipping of Choreo and
PathPlanner stays off. `adjustPoseByAlliance` converts only poses, so `FieldFrame` also converts velocity and
acceleration by the same rules.

[wpilib-coordinates]: https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html

## 6. Following a Choreo path

In each loop `ChoreoDriver`:

1. Moves its place on the schedule forward.
2. Reads the pose and velocity that belong to it.
3. Adds a correction for the position and heading error.

`DriveOutput` then scales the velocity to -1.0 to 1.0 and calls `holonomicDrive`. The path keeps Choreo's own speeds and
timing, so an undisturbed run is as fast as Choreo planned it, as far as the robot can keep up.

**The schedule can run slower than real time.** This one mechanism covers three needs:
- A speed limit for a part of the path, instead of `setCurrentOutputLimits`.
- A robot that falls behind, for example after being pushed. The path waits instead of running away.
- A smooth start when rejoining a path (section 8).

Choreo's force for each wheel isn't used, because `holonomicDrive` has no input for it. The robot can lag a little in
hard acceleration. Set Choreo's limits slightly below what the robot can really do.

Both drivers need a drive base with `supportsHolonomicDrive()` and drive velocity control enabled. Otherwise the
constructor throws an exception. If velocity control turns off during a path because of an encoder fault, PathingLib
logs a warning and continues at reduced speed.

## 7. The planners

### Choreo
Read the `.traj` file directly into WPILib's `HolonomicTrajectory`. This is what `ARCHITECTURE.md` suggests, and it
needs no Choreo library on the robot.

- The file has a version number. A version we don't know is an error at boot, not a guess.
- Choreo 2027 is still changing, so the reader is written against its released format.

### PathPlanner
Build on the rewrite, not on today's version. The rewrite replaces timed paths with a follower that decides the speed as
the robot drives, and that suits paths made during the match:

- Its `PathFollower` is a plain class: robot pose and velocity in, wanted velocity out. It fits `PathDriver` and our
  tasks, without `AutoBuilder` or WPILib commands.
- It has no schedule to fall behind, so a push or a new route needs no special handling.
- It slows down for corners using the robot's grip and steering speed.
- It has separate results for reaching the target and for finding no route.

What `PathPlannerDriver` must handle, from reading the rewrite:

| PathPlanner behavior | What PathingLib does |
| --- | --- |
| Without a valid `navgrid.json` it plans as if the field were empty | Check it at boot. Reject pathfinding if bad |
| The map has no robot size | Enlarge obstacles by half the robot's diagonal (24.04 inches here) plus a margin |
| A target inside an obstacle becomes the closest free place | Compare the two. Too far apart is `INVALID_TARGET` |
| Its velocity is in robot directions | Turn it into field directions, so that our gyro assist doesn't add to it |
| It assumes a 20 ms loop unless told otherwise | Give it our 10 ms |

If the rewrite isn't released in time, step 3 waits. The Choreo part doesn't depend on it.

### Versions

| | Newest 2027 build | With our WPILib 2027.1-1.0-beta |
| --- | --- | --- |
| PathPlanner | alpha 4.1, for WPILib alpha 7 | Doesn't compile: it uses `Units`, now `UnitConversions` |
| PathPlanner, the rewrite | None | Not checked |
| ChoreoLib | alpha 3, for WPILib alpha 7 | Its WPILib imports exist. Not needed with our own reader |

WPILib's final 2027 release is expected in January. Check all of them again then, before adding anything to
`vendordeps`.

## 8. Interrupting and rejoining

| Way to rejoin | Decision |
| --- | --- |
| Continue at the time that would have been reached | No. The target jumps far ahead of the robot |
| Start the path again | No. It repeats work already done |
| Go to the closest point | Possible, but the robot may have to turn back |
| **Go to a point a little ahead of the closest unfinished point** | **Yes** |

1. `interruptWith` saves the progress in a `ResumePoint` and starts PathPlanner from the robot's current velocity.
2. `resume` finds the closest point that isn't behind the saved progress, then moves a set distance ahead.
3. If that point can't be reached, it tries later points. If none works, the result is `NO_PATH`.
4. PathPlanner drives there, then Choreo takes over. The schedule starts at the speed the robot really has, then
   rises to normal.

Rules:
- `DriveOutput` limits how fast the velocity can change at the handover, so the robot doesn't jerk.
- Markers that were skipped are reported. Robot code decides if they matter.
- A rejoined path takes longer than planned. The caller's timeout must allow for it.

**A target that moves:** PathPlanner plans again, but only if the target moved more than a set distance, not more often
than a set interval, and not close to the end. The robot keeps driving the old route until the new one is ready.

## 9. When something goes wrong

| Problem | What happens |
| --- | --- |
| Path file missing or damaged | Reported at boot. The program keeps running, and that path can't be started |
| Unknown path name | Exception at setup, with the name in the message |
| Target is NaN or outside the field | `INVALID_TARGET`, the robot doesn't move |
| No start pose or vision pose yet (`isFieldHeadingKnown` is false) | `POSE_UNKNOWN`, the robot doesn't move |
| Planner finds nothing, or takes too long | `NO_PATH`, the robot is stopped |
| Planner throws an exception | Logged, `NO_PATH`. The planner thread keeps running |
| Robot is pushed off a Choreo path | The schedule waits. Too far for too long: `OFF_PATH`, or rejoin if allowed |
| Vision makes the position jump | Same as being pushed. The correction is limited, so the robot doesn't lunge |
| Vision corrects the position during a path | The auto chooses the localization mode, as it does today |
| Robot is blocked | `TIMED_OUT`, the robot is stopped |
| Robot is disabled or the mode ends | Canceled. Nothing continues when the robot is enabled again |
| Canceled while a route is being planned | The late result is thrown away. Every request has a number to detect this |
| PathPlanner breaks or is removed | Planned paths and all existing autos still work |

`POSE_UNKNOWN` has a gap: TeleOp restores the pose from the end of Autonomous, and that marks the heading as known, even
if Autonomous never set a pose. So every auto must set its start pose, also one that doesn't drive.

An auto must have an answer for every result that isn't `COMPLETED`, for example skipping to the next step.

## 10. Testing

| Level | What it shows |
| --- | --- |
| Unit tests | Conversions in both frames, both alliances, 350 to 10 degrees, schedule, rejoin points |
| Unit tests with a fake drive base | Cancel in every state, timeout, no path, rejected requests, ownership |
| Random maps with a fixed seed | The driven route touches no obstacle, checked by separate code |
| Simulator, real time | Whole sequences: Choreo, interrupt, pathfind, rejoin, next path |
| Simulator, fast | The same autos in seconds, many times with different timing |
| Robot, at low speed first | Correction gains, real error, loop time |

- The simulator has no walls, game pieces, cameras or wheel slip. It can't show that a robot avoids a real obstacle.
- **Fast simulator:** `.\gradlew run "-PsimAuto=fast"` runs one auto without a window, and `search` repeats it with
  different timings. PathingLib autos can run in it, but its path time and path error come from
  `TrcPurePursuitDrive.getPath()`, so they stay empty for PathingLib. `AutoRunner` in `src/sim` needs a small addition
  to measure both. `tune` tunes only Pure Pursuit.
- "Compiled", "unit tested", "simulated" and "ran on a robot" are reported separately.
- **Before relying on it in a match:** drive the same path several times with PathingLib and Pure Pursuit, and compare
  time and error. Do it in the fast simulator first, then on the robot.

The data log gets the state, result, active path, progress, schedule speed, robot pose, wanted pose, position error,
rejoin point and owner. AdvantageScope can show all of them.

## 11. Build order

Each step is useful alone and is its own pull request.

| Step | Contents | Needs |
| --- | --- | --- |
| 1 | `PathingMgr`, `DriveOutput`, `ChoreoDriver`, `FieldFrame`, with hand-made paths | WPILib 2027 on the PC |
| 2 | `ChoreoLoader` | Choreo's released 2027 file format |
| 3 | `PathPlannerDriver` and the obstacle map | A release of the PathPlanner rewrite |
| 4 | Interrupt, rejoin, moving targets | Steps 1 to 3 |
| 5 | One auto on the robot, behind the switch | A robot |

## 12. Risks

- **The PathPlanner rewrite is unfinished.** It can change, or come too late for the season. Only `PathPlannerDriver`
  depends on it, and our own planner from project 1 is the fallback.
- **Two ways of driving.** Choreo and PathPlanner paths have separate gains, so both must be tuned.
- **`trclib` path following will change.** PathingLib uses only `TrcDriveBase`, `TrcAutoTask` and `TrcEvent`.
- **Timed paths need good tuning.** The speed and acceleration limits must be measured on the robot. Limits that are too
  high make every path fall behind.
- **The obstacle map must be right.** Its numbers come from the official field drawings, not from estimates.
- **Memory use.** WPILib and PathPlanner create new objects in every loop. `CLAUDE.md` asks for no allocation in the
  loop, so this must be measured or avoided.
- **Swerve and mecanum only** in the first version.

## 13. Decisions

1. **Choreo:** the repo owner has allowed this experiment. `PROJECTS.md`, `ARCHITECTURE.md` and `CLAUDE.md` still say
   that Choreo is on hold for everything else.
2. **Branch:** `aaryaman/pathing-lib`, named as `INSTRUCTIONS.md` asks.
3. **Pathfinding:** wait for the PathPlanner rewrite. Project 1 stays the fallback.
4. **First auto:** `CmdBordieAuto`, later. It is on the `Offseason` and `Simulation` branches and uses the library from
   before 2027, so it must be ported first.

## 14. To do

The steps are the ones in section 11. A step is done when its tests pass and it is reviewed.

### Before coding
- [x] Write the proposal
- [x] Check that `trclib` supports the field center
- [x] Answer the open questions, see section 13
- [ ] Install the WPILib 2027 release, use its Java 25, then compile the project and run its tests without changes
- [ ] Check the 2027 versions of Choreo, PathPlanner and PhotonVision again, and update section 7

### Step 1: follow a path
- [ ] Agree on the public methods of `PathingMgr`
- [ ] `FieldFrame`, with tests for both origins and both alliances
- [ ] `ChoreoDriver`, with paths made by hand
- [ ] `DriveOutput`, with one active driver and a limit on velocity changes
- [ ] `PathingMgr`, with results, timeout, cancel and ownership
- [ ] Check that every auto sets its start pose (section 9)
- [ ] The switch in `RobotParams.Preferences`, off by default
- [ ] Data log values
- [ ] Drive a path in the simulator
- [ ] Ask to add PathingLib's path to the measurements of `AutoRunner` in `src/sim`

### Step 2: Choreo files
- [ ] Measure the robot's real speed and acceleration limits, and set them in Choreo
- [ ] `ChoreoLoader`, with tests for missing, damaged and unknown version files
- [ ] Pass on Choreo's events
- [ ] Drive a real Choreo path in the simulator

### Step 3: PathPlanner
- [ ] Wait for a release of the PathPlanner rewrite
- [ ] Check which way its +X points
- [ ] Make the obstacle map from the official field drawings, enlarged for the robot's size
- [ ] `PathPlannerDriver`, with tests for no map, no route and a blocked target
- [ ] Measure how long a search takes
- [ ] Test random maps

### Step 4: interrupt and rejoin
- [ ] `interruptWith`, `resume` and `ResumePoint`
- [ ] Targets that move
- [ ] Test a whole sequence in the simulator: Choreo, detour, rejoin, next path

### Step 5: on the robot
- [ ] Tune at low speed, then raise it
- [ ] Compare with Pure Pursuit on the same path, several runs each
- [ ] Later: port `CmdBordieAuto` to this branch, then move it to PathingLib

### 2027 robot
- [ ] Use the field center: driver forward heading, pose alliance, new field numbers (section 5)
- [ ] Load a field center tag map on the vision computer, or convert the poses from several tags
