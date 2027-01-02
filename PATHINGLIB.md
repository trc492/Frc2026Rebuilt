# PathingLib architecture

Status: December 31, 2026. The first version is written, with today's test versions of WPILib, PathPlanner and Choreo.
It passes its unit tests and runs in the simulator. **It has never run on a robot.** Section 10 has the details.

"The PathPlanner rewrite" is its open, unreleased
[pull request 1193](https://github.com/mjansen4857/pathplanner/pull/1193), as of December 28.

## 1. Summary

PathingLib adds planned paths (Choreo) and paths made during the match (PathPlanner) to our robots, without replacing
the code we already have.

**The main idea: Choreo for paths planned before the match, PathPlanner for paths made during it, and one follower that
drives both.** Both planners make the same kind of path, a pose and a velocity for every time. The follower drives only
one path at a time, so the two can't fight over the drive base.

- It is a contributed package, `pathinglib`, next to `trclib` and `frclib`. Neither of those changes.
- It uses our events, state machines, ownership, odometry and drive base. It doesn't use WPILib commands.
- `TrcPurePursuitDrive`, `TrcPidDrive` and the existing autos stay as they are.
- It works with the 2026 blue wall origin and the 2027 field center origin.
- It is off by default. `useChoreoPaths` and `usePathfinding` in `RobotParams.Preferences` turn it on. With both off,
  the robot works as it did before.

### Which tool does what

| Scenario | Path from | Method | Why |
| --- | --- | --- | --- |
| Planned auto, known places | Choreo `.traj` file | `followTrajectory` | Fastest route, made before the match |
| Game piece found by vision | PathPlanner | `interruptWith` | A Choreo path can't change in the match |
| Back to the planned path | PathPlanner, then Choreo | `resume` | Rejoins ahead instead of starting again |
| Button to a scoring place | PathPlanner | `pathfindToPose` | The robot can start from anywhere |

PathPlanner's `AutoBuilder` isn't used. It needs WPILib commands, and it would be a second way to command the drive
base.

## 2. What stays ours

Choreo and PathPlanner normally come with their own way to run a robot. We take only the part that we don't have.

| Job | Who does it | Why |
| --- | --- | --- |
| Fast paths made on a PC | Choreo | We have nothing like it |
| Finding a way around obstacles, and its timing | PathPlanner | We have nothing like it |
| Sequencing | `TrcStateMachine`, `TrcAutoTask`, `TrcEvent` | All our autos and auto tasks use them |
| Robot position | `TrcDriveBase` odometry and `TrcVisionLocalizer` | Two pose estimators would disagree |
| Wheel control | `TrcDriveBase.holonomicDrive` | It has our velocity control and encoder fault handling |
| Ownership | `TrcExclusiveSubsystem` | It already keeps the driver's sticks out of an auto task |
| Following a path on schedule | `TrajectoryDrive`, by Noah | Pure Pursuit follows points, not a time schedule |

Two features of today's autos need an equivalent, because the autos depend on them:

- **Limiting the speed.** `teamcode` gives a path its power limits with `PathParams.setOutputLimits`, and changes them
  in the middle of a path with `setCurrentOutputLimits` (12 calls of each). Capping the power of a timed path would
  make the robot fall behind. Set the limits in Choreo instead.
- **Doing something at a waypoint.** Pure Pursuit has a waypoint callback (`PathParams.setWaypointCallback`). A Choreo
  path has named markers, and each one signals a `TrcEvent`.

## 3. Architecture

```mermaid
flowchart TD
    SM["Auto or TeleOp state machine"] -->|request, event, timeout| MGR["PathingMgr"]
    FILE["Choreo .traj file"] --> LOAD["ChoreoPath<br/>read by ChoreoLib"]
    LOAD -->|planned path| SM
    MGR -->|target pose| PP["PathPlannerSearch<br/>finds a way"]
    PP -->|route| MGR
    MGR -->|one path at a time| TD["TrajectoryDrive<br/>follows the time schedule"]
    TD -->|holonomicDrive| DB["TrcDriveBase"]
    DB -->|position| TD
```

| Class | Job | Author |
| --- | --- | --- |
| `ChoreoPath` | A Choreo path with its markers. Converts the field frame and the alliance | Noah, now with ChoreoLib |
| `TrajectoryDrive` | Follows a timed path. The only class that drives | Noah |
| `CmdTrajectoryDrive` | Command that drives one path with `PathingMgr` | Noah |
| `PathingMgr` | The public API: requests, ownership, timeout, result. Extends `TrcAutoTask` | New |
| `PathPlannerSearch` | Finds a route on the map. The only library class that uses PathPlanner | New |
| `RoutePlanner` | Interface of `PathPlannerSearch`, so that another planner can replace it | New |
| `ResumePoint` | Remembers where a path was left, creates the part to stop and the rest of the path | New |
| `JoinSearch` | Calculates the way of a moving robot into a path on its own thread | New |
| `JoinPlanner` | The calculation for `JoinSearch`: simulates many ways back and returns the best one | New |
| `Approach` | The slow straight drive to a target next to an obstacle, for `alignToPose` | New |
| `DriverAlign` | Lines up with the closest target while the driver holds a button | New |
| `TrajectoryTuner` | Tunes the gains of `TrajectoryDrive` in Test mode | New |
| `StartPoseCheck` | Tells people before a match how to move the robot to its start pose. Never drives | New |

`PathingMgr` uses `TrajectoryDrive` without changing it. The robot's numbers for PathPlanner are in `DriveBase`.

### Threads

| Work | Thread |
| --- | --- |
| Requests, states, events | Main robot thread, 10 ms (`POST_PERIODIC_TASK`) |
| `TrajectoryDrive` | IO thread, 10 ms (`OUTPUT_TASK`), right after odometry |
| `PathPlannerSearch` | Its own `TrcPeriodicThread`, and one that PathPlanner creates |
| `JoinSearch` | Its own `TrcPeriodicThread` |
| Reading files | Once at boot, or when the dashboard choices are submitted |

A finished path never changes, so it can be handed to another thread. A route search takes about 50 ms on a PC, and
the way back into a path up to 19 ms in 80 tries. Neither was measured on the robot controller. The simulator can run faster than real time: it waits for the threads of `trclib`,
and so also for the search.

## 4. Using it from robot code

```java
// Planned path. The robot must be at its start.
pathingMgr.followTrajectory(owner, trajectory, markers, event, timeout);
// The same, but after a push the robot may lose 0.02 s for each inch of this path that it doesn't miss.
pathingMgr.followTrajectory(owner, trajectory, markers, event, timeout, 0.02);
// Path made now, to any pose. It doesn't matter where the pose comes from.
pathingMgr.pathfindToPose(owner, targetPose, event, timeout);
// Path made now, to a pose right next to an obstacle. The last 24 in are slow and straight, driving forward.
pathingMgr.alignToPose(owner, scorePose, new TrcPose2d(-24.0, 0.0, 0.0), event, timeout);
// The target moves. Can be called in every loop.
pathingMgr.updateTarget(newTargetPose);
// Leave the planned path for a target, then come back to it.
ResumePoint resumePoint = pathingMgr.interruptWith(owner, fuelPose, event, timeout);
pathingMgr.resume(owner, resumePoint, event, timeout);
// Once at boot: go back without the caller if the robot is pushed away, up to 2 times, with 3 s more each time.
pathingMgr.setAutoRejoin(2, 3.0, this::relocalizeAfterPush);
// Without setAutoRejoin, or after its last try, the result is OFF_PATH. Finish the trajectory anyway.
pathingMgr.resume(owner, pathingMgr.getResumePoint(), event, timeout);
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
  `NO_ROUTE`, `INVALID_TARGET`, `POSE_UNKNOWN`, `OFF_PATH`, `BUSY`, `NOT_FOLLOWING` or `NOT_OWNER`.
- The event is signaled on completion and timeout, like our other followers. It is canceled for everything else.
- **Every request ends its event, including a rejected one.** Otherwise a state machine would wait forever.

### Ownership rules

1. A new request while a path is active is rejected with `BUSY`. Only `interruptWith` and `cancel` can end it early.
2. The drive base always has an owner. If the caller gives none, `PathingMgr` uses its own name, so the sticks can't
   interfere in TeleOp.
3. Every way out stops the drive base and releases what was acquired: completed, canceled, timed out or failed. A
   caller that had the ownership before keeps it.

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

**The rule: outside of the two planner classes, everything is in the robot's frame.** `ChoreoPath` and
`PathPlannerSearch` read that frame from `TrcField.getField().getOrigin()` and convert on the way in and out.

| Source | Origin | 2026 robot | 2027 robots |
| --- | --- | --- | --- |
| Choreo, file version 3 | Blue wall | Units only | Convert |
| PathPlanner, alpha 4.1 | Blue wall | Units only | Convert |
| PathPlanner, the rewrite | Field center | Convert | Units only, if its +X is also toward the blue wall |

- The rewrite's code doesn't say which way its +X points. WPILib's direction is likely, but this must be checked before
  it is used. If it is wrong, the robot drives to the opposite side of the field.
- If Choreo moves to the field center too, only `ChoreoPath` changes.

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
The default tag map of PhotonVision 2027 uses the field center, but a vision computer that was set up for 2026 can still
have a blue wall map. PathingLib doesn't depend on vision and doesn't change it.

- **2026 robot:** vision, odometry and paths all use the blue wall. Nothing to convert, but the vision computers need a
  blue wall map, not the default one.
- **2027 robot with a blue wall map on the vision computer:** the two kinds of vision poses are in different frames. A
  pose from one tag is already in the field center frame, and a pose from several tags is still in the blue wall frame.
  **Convert only the poses from several tags**, where `teamcode` reads them.
- Don't use `TrcVisionLocalizer.setRobotPoseConverter` for this if both kinds are used. It converts every pose, so it
  would break the ones that are already right.
- **When the vision computer has a field center map:** remove that conversion. PathingLib doesn't change.

A target pose given to PathingLib must be in the robot's frame. A pose in the wrong frame can still be a valid place on
the field, so PathingLib can't detect that mistake.

### Alliance
Choreo paths are written for one alliance and converted once with `ChoreoPath.flipAlliance`, when the alliance is
known. Targets are converted with `adjustPoseByAlliance`, like all our poses. The flipping of PathPlanner isn't used.

[wpilib-coordinates]: https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html

## 6. Following a path

In each loop `TrajectoryDrive`:

1. Looks up the pose and velocity for the time since the start.
2. Adds a correction for the position and heading error.
3. Scales the velocity to -1.0 to 1.0 and calls `holonomicDrive`.

The schedule doesn't wait for a robot that falls behind. If the robot is more than 24 inches or 60 degrees off, the
drive is canceled and the result is `OFF_PATH`.

Choreo's force for each wheel isn't used, because `holonomicDrive` has no input for it. Set Choreo's limits slightly
below what the robot can really do.

It needs a drive base with `supportsHolonomicDrive()` and drive velocity control enabled. Otherwise the constructor
throws an exception.

## 7. The planners

### Choreo
ChoreoLib reads the `.traj` file, and `ChoreoPath` converts it into WPILib's `HolonomicTrajectory`. Only `ChoreoPath`
uses ChoreoLib.

| ChoreoLib feature | Used | Why |
| --- | --- | --- |
| Reading and checking files, markers | Yes | Choreo's developers keep it up to date with their format |
| Splits | Yes, `ChoreoPath.loadSplits` | Stop in the middle, e.g. to shoot. No path of ours has a split yet |
| List of paths | Yes, in the error message | Shows what can be loaded |
| Flipping for the other alliance | No | Ours works in both field frames |
| Forces of the wheels | No | `holonomicDrive` has no input for them |
| Auto routines, triggers, chooser | No | They need WPILib commands |

ChoreoLib reads a missing number as 0, which would send the robot to the corner of the field. So `ChoreoPath` rejects a
path whose position jumps.

**Headings in Choreo.** Choreo ignores the heading of a waypoint if only the heading is fixed. To make the robot face
somewhere, fix the heading **and** the position. If two fixed headings are about 180 degrees apart, it can turn either
way, so fix one in between. `ChoreoPathTest` checks this for every path in `deploy/choreo`.

### PathPlanner
We use alpha 4.1. Its search and its timing are used without its commands. What `PathPlannerSearch` does about its
behavior, found by reading and testing it:

| PathPlanner alpha 4.1 | What we do |
| --- | --- |
| Without a valid `navgrid.json` it plans as if the field were empty | Read it at boot. No pathfinding if it is bad |
| If there is no way, it returns a straight line through the obstacle | Check every route with the map |
| A robot close to an obstacle can get a route through it | Drive to the closest free place first |
| About 1 of 100 routes cuts a corner by more than 4 inches | Block that corner and search again, up to 3 times |
| A target in an obstacle becomes the closest free place | Reject it with `INVALID_TARGET` |
| It thinks that a robot can change its direction at once | Stop first if the robot is too fast (section 8) |
| It can return the result of the search before | Check that the route starts and ends at the right places |
| It can't turn in place | Make the route ourselves if it is shorter than 0.3 m |
| Its turn rates don't always match its headings | Calculate them from the headings |
| A too low current limit gives routes that take no time | Exception at setup |
| Its first search is slow | Do one at boot |

**The map** is `deploy/pathplanner/navgrid.json`, PathPlanner's own default map of the 2026 field with one change:
9 cells next to the red hub are blocked, because the default map leaves less room there than at the blue hub. Edit it
with the PathPlanner app. Its obstacles leave room for our robot: in 2800 random routes, the center of the robot stayed
at least 25 inches from a hub, and half the diagonal of the robot with bumpers is 24.04 inches. The map was only
compared with the positions of the hub AprilTags, not with the field drawings.

**When the rewrite is released**, it replaces the timing: its follower decides the speed while the robot drives. Then
only `PathPlannerSearch` has to change, or a new class next to it.

### Versions

| | Version | With our WPILib 2027.1-1.0-beta |
| --- | --- | --- |
| PathPlanner | alpha 4.1, for WPILib alpha 7 | Works. One method that we don't use needs a removed class |
| ChoreoLib | 2027 alpha 3, for WPILib alpha 7 | Works |

`vendordeps/PathplannerLib-2027.0.0-alpha-4.1.json` is PathPlanner's file with two changes: the WPILib version, because
PathPlanner has no build for the beta, and `json-simple`, which it needs and WPILib doesn't contain anymore. The one of
ChoreoLib only has the WPILib version changed. Replace both when there are builds for our WPILib version.

## 8. Interrupting and rejoining

| Way to rejoin | Decision |
| --- | --- |
| Continue at the time that would have been reached | No. The target jumps far ahead of the robot |
| Start the path again | No. It repeats work already done |
| Go to the closest point | Possible, but the robot may have to turn back |
| **Merge into the path at speed, close to the first unfinished point** | **Yes** |

1. `interruptWith` remembers the time in the path, and searches from where the robot will be 0.1 s later. The robot
   drives on until the route is ready.
2. A moving robot doesn't stop to turn into a route or back into a path. `JoinPlanner` simulates how it drives from
   the velocity it has: it always steers to a target on the path, with limited acceleration (idea from BLine). The
   target waits while the robot is far away and gets to its planned speed as the robot gets closer. It simulates
   hundreds of such ways, and uses the one with the lowest cost (step 5). They differ in how close the target stays,
   where on the path it starts (up to 2 s later), how much of the wheels turning gets, and whether the robot first brakes
   or steers away, e.g. around a corner. Moving and turning share the limits of the wheels.
3. All of these ways are checked with the map, and one that goes through a blocked place is thrown out. A robot that
   starts at a blocked place may leave it, but not get deeper into it. If no way is free, e.g. because the robot moves
   toward an obstacle, it brakes as hard as it can and looks for a free way again until it stands still.
4. If a route can't be reached like that, the robot stops and searches again. During a path it stops on that path,
   because that way is known to be free.
5. `resume` first tries the same from the remembered time. The cost of a way is its time, plus 0.12 s for
   each radian that it turns, plus the cost of each inch of the path that it misses. The last one can be different for
   each path (`followTrajectory`), otherwise it is 0.01 s (`setMissedPathCost`). With 0 the robot is as fast as
   possible and can cut to the other side of a loop. With 0.02 it picks up almost everything. If there is no free way,
   it chooses a point of the next 2 s of the path in a similar way, and searches a route there.
6. If that point can't be reached, it tries later points. If none works, the result is `NO_ROUTE`.
7. While the robot drives a route back, it tries step 2 again every 0.1 s and leaves the route as soon as that is free
   and faster. Otherwise it stops at the end of the route, and the rest of the Choreo path starts slowly.
8. The ways of step 2 are calculated on another thread (`JoinSearch`), because that can take longer than a loop. They
   start where the robot will be 0.02 s later. If there is no answer after 0.1 s, the robot goes on as if there were
   no free way.
9. The map keeps more distance from the hub than our paths do. A way back may go through a blocked place if the path
   itself goes within 2 in of it with about the same heading (15 degrees).

Limits:
- **A way back can skip a part of the path**, more if missing it costs less (step 5).
- All ways are checked with the center of the robot. The map is wide enough for the robot in every direction, but not
  for a deployed intake.
- A robot that is pushed past the end of a path, or toward an obstacle, has to brake and come back. In the simulator
  that costs up to 1.4 s. A push through or into a wall can't be simulated.
- The robot brakes while PathPlanner searches, about 0.05 s, if it isn't driving a path.
- The events of skipped markers are canceled. Robot code decides if they matter.
- A rejoined path takes longer than planned. The timeout given to `resume` must allow for it.

**Going back without the caller:** `setAutoRejoin` turns it on. This robot uses it (`Robot`), so an auto needs no code
for a push. On a planned path the robot does the same as with `resume`, and the markers that are left still come. On a
route it searches a new one to the same target. It doesn't go back:
- after the last try,
- if it was too far away in the first 0.25 s, because then it was never on the path, e.g. at a wrong start position,
- if somebody canceled the drive, or if its position is invalid.

`TrajectoryDrive` alone never goes back.

**Small pushes:** with `setAutoRejoin`, a robot that is more than 8 in off a planned path (`setMaxCorrection`) turns back
into it like in step 2, up to 10 times per second. `TrajectoryDrive` alone would pull it straight back, with sharp turns.
This doesn't count as a try.

**A target that moves:** `updateTarget` searches again, but only if the target moved more than 6 inches, not more often
than every 0.25 s, and not in the last 0.5 s. The robot drives the old route until the new one is ready.

### Aligning to a target next to an obstacle
`pathfindToPose` can't get to a scoring place, because the map keeps the robot away from everything. `alignToPose` does
it in two parts, in TeleOp from any place or in Auto:

1. **A route to the start of the straight part.** The caller says where that is, seen from the robot at the target. The
   map must be free there. A robot that is in front of the target already skips this part.
2. **A slow straight drive to the target** (`Approach`), at most 30 in/s (`setApproach`). Three motion profiles of
   WPILib (`TrapezoidProfile`) plan the distance, the error to the side and the turn. `TrajectoryDrive` drives them
   and corrects the error, like a `ProfiledPIDController`. It is done within 0.5 in and 1 degree, almost at rest.

- The closer the robot is to the target, the less it may be off to the side, or it could hit what is next to it. If it
  is pushed too far, it backs out and tries again. This counts as a try of `setAutoRejoin`. Without that, the result is
  `OFF_PATH`.
- `updateTarget` also works here, with the same target pose as `alignToPose`. It uses the average of about 0.25 s,
  because a camera measures a bit differently each time.
- Nothing checks if the straight part is free.
- The robot can't be closer to the target than its position is right, so **the cameras must see AprilTags on the way**.
  In the simulator, with a position that was up to 3 in wrong in each direction at the start, it ended at most 0.3 in
  off if the cameras faced the tags at the target. If the turret looked somewhere else, it was up to 4 in off.
- A correction by the cameras during the straight part can look like a push. In 2 of 263 tries with a wrong position,
  the robot used up its tries and stopped with `OFF_PATH`.

`DriverAlign` does this for a driver: it takes the closest of several targets, and gives the control back when the button
is released or a stick is moved. The stick must have been released once since the button was pressed. On this robot,
the driver holds A to drive to the closer climb position, if `usePathfinding` is on. The climb poses in `RobotParams`
are still estimates.

### Tuning TrajectoryDrive
`TrajectoryTuner` adds three items to the Tune Subsystem test. **The robot moves, with the speed of a route.** Turn on
`useChoreoPaths` first. Get the gains of the wheels right before this, with `DriveBase.Characterize`.

| Item | Moves | Kp on the dashboard | Ka on the dashboard |
| --- | --- | --- | --- |
| `TrajectoryDrive.X` | Forward and back | Position gain, the same for X and Y | Acceleration time |
| `TrajectoryDrive.Y` | Left and right | Position gain, the same for X and Y | Acceleration time |
| `TrajectoryDrive.Turn` | Turns in place | Heading gain | Not used |

1. Choose the Tune Subsystem test, write the name of the item on the dashboard, and start Test mode.
2. The operator presses AltFunc+Start. It shows the gains, and the robot pose becomes the origin.
3. Start or DpadUp drives to the target, 60 in or 90 degrees by default. DpadDown drives back. Back stops, and so does
   any button of the driver. The target is on the dashboard too, the robot needs at least that much room.
4. The dashboard shows how far the robot was off at most, how far at the end, and how much later than planned it was
   done. The graph shows the planned and the real position.
5. Change Kp and drive again. Too low: it is far off, and late at the end. Too high: it shakes. The new values are
   used for all paths until the robot program restarts, so copy good ones to `trajectoryDriveParams`.

### Using it on another robot
Copy these to the new repo:
- the `pathinglib` folder. Nothing in it belongs to one robot or game,
- `ChoreoLib` and `PathplannerLib` from `vendordeps`, in versions for the WPILib of that repo,
- the map in `deploy/pathplanner`. Each game needs its own.

It needs `trclib` and a swerve drive. `teamcode` only needs the numbers of the robot and a few lines. `DriveBase` and
`Robot` of this robot show all of it:

| What | Where it is set |
| --- | --- |
| Gains, max turn velocity | `TrajectoryDrive.Params` |
| Mass, size, wheels, motors, speed of the routes | `PathPlannerSearch.Params`, in inches, degrees and kg |
| How hard it turns back into a path, speed of an approach | `PathingMgr.Params` |
| What to create once at boot | `TrajectoryDrive`, `TrajectoryTuner`, `PathPlannerSearch`, `PathingMgr`, `DriverAlign` |
| Target poses and buttons | Robot code, they are different in each season |
| What to do at the markers of a path | `ChoreoPath.setMarkerHandler`, before each drive |

Without a planner (`PathingMgr` with null), only planned paths work, and the robot doesn't go back after a big push.
`src/sim/java/sim` has the checks for the simulator. They use the field and the paths of this robot, so they are only a
starting point for another one.

## 9. When something goes wrong

| Problem | What happens |
| --- | --- |
| Path file missing or damaged | `ChoreoPath` throws an exception that the caller must handle |
| Map missing or damaged | Reported at boot. Only planned paths can be driven |
| Target is NaN, in an obstacle or outside the field | `INVALID_TARGET`, the robot stops |
| No start pose or vision pose yet (`isFieldHeadingKnown` is false) | `POSE_UNKNOWN`, the robot doesn't move |
| Planner finds nothing in 0.5 s | `NO_ROUTE`, the robot is stopped |
| Planner never answers | `NO_ROUTE` after 2 s |
| No target, trajectory or resume point (null) | Rejected. A trajectory that is being driven continues |
| Somebody else owns the drive base | `NOT_OWNER`. `TrajectoryDrive` alone cancels the event and the markers |
| Planner throws an exception | Logged, `NO_ROUTE`. The planner thread keeps running |
| Robot is pushed off a path | It is corrected. Too far: it goes back by itself (section 8), or stops with `OFF_PATH` |
| Vision makes the position jump | Same as being pushed |
| Vision corrects the position during a path | The auto chooses the localization mode, as it does today |
| Robot is blocked | `TIMED_OUT`, the robot is stopped |
| Robot is disabled or the mode ends | Canceled. Nothing continues when the robot is enabled again |
| Calculating the way back takes too long | The robot stops and searches a route |
| Canceled while a route is being planned | The late result is thrown away |
| PathPlanner breaks or is removed | Planned paths and all existing autos still work |

**Data log**, for AdvantageScope. The real pose is `DriveBase/pose`.

| Value | Meaning |
| --- | --- |
| `trajectoryDrive/targetPose` | Where the robot should be now. Show it as a ghost |
| `trajectoryDrive/positionError`, `headingError` | How far off it is, in inches and degrees |
| `pathingMgr/state`, `result` | What it is doing, and why the last request ended |
| `pathingMgr/searchTarget` | Where it searches a route to |
| `pathingMgr.search/duration`, `pathingMgr.joinSearch/duration` | How long the calculations take in seconds |

**Before a match**, `StartPoseCheck` compares a measured pose with the start pose of the auto and returns a text for the
dashboard, e.g. "Move 3.7 in forward, Move 3.3 in right, Turn 5.0 deg right". The directions are the ones of the robot.
It knows no game, field or camera. In this robot, `useStartPositionCheck` turns it on, and `FrcDisabled` calls it with
the pose of the cameras. They need at least two AprilTags in a frame.

`POSE_UNKNOWN` has a gap: TeleOp restores the pose from the end of Autonomous, and that marks the heading as known, even
if Autonomous never set a pose. So every auto must set its start pose, also one that doesn't drive.

An auto must have an answer for every result that isn't `COMPLETED`, for example skipping to the next step.

## 10. Testing

| Level | Result |
| --- | --- |
| Compiled | Yes, with WPILib 2027.1-1.0-beta |
| Unit tests | `ApproachTest`, `PathPlannerSearchTest`, `ResumePointTest`, `ChoreoPathTest`, `TrajectoryDriveTest` pass |
| Simulator, `.\gradlew run "-PsimAuto=pathing"` | All checks pass (`PathingRunner`) |
| Simulator, `.\gradlew run "-PsimAuto=trajectory"` | Checks of Noah's classes pass, with the switches on too |
| Tuning, `.\gradlew run "-PsimAuto=recovery"` | Prints lost time and missed path for several costs, 40 pushes each. The costs of the DCMP paths are in `CmdDcmpAuto` |
| Web page, `.\gradlew run "-PsimAuto=web"` | Push the robot off its path by hand and see how it comes back (`PathingWeb`) |
| Test mode choice "Pathfind Drive" | Compiled only |
| Robot | **Not tested** |

`PathingRunner` tunes `TrajectoryDrive`, drives around the hub, aligns to a place next to it, follows a moving target,
leaves a Choreo path and finishes it, and checks cancel, timeout, bad targets, a wrong start, disabling, ownership, a
big push, and a planner that never answers.

- In `web` and `recovery`, the odometry doesn't know about a push. Only the simulated cameras can correct it, with the
  errors of real ones. The pushes in `trajectory` and `pathing` are told to the odometry, to test driving alone.
- The simulator has no walls, game pieces or wheel slip. It can't show that a robot avoids a real obstacle.
- **It can't show if Choreo or Pure Pursuit is faster either.** Without wheel slip, Pure Pursuit gets through turns that
  a real robot can't drive, and Choreo plans with real grip. Compare the time and error on the robot, several runs each.

## 11. Build order

| Step | Contents | State |
| --- | --- | --- |
| 1 | Follower for timed paths | Done, by Noah |
| 2 | Loader for Choreo files | Done, by Noah, then changed to ChoreoLib |
| 3 | `PathPlannerSearch` and the map | Done with alpha 4.1 |
| 4 | `PathingMgr`: interrupt, rejoin, moving targets | Done |
| 5 | On the robot | Open |

## 12. Risks

- **PathPlanner alpha 4.1 isn't made for our WPILib version.** The next version can need changes. Only
  `PathPlannerSearch` and the setup in `DriveBase` depend on it.
- **The numbers of the robot are estimates.** Mass, friction and route limits in `DriveBase` weren't measured.
- **`trclib` path following will change.** PathingLib uses only `TrcDriveBase`, `TrcAutoTask` and `TrcEvent`.
- **Timed paths need good tuning.** The speed and acceleration limits must be measured on the robot. Limits that are too
  high make every path fall behind.
- **The obstacle map must be right.** Check PathPlanner's default map with the official field drawings.
- **Memory use.** A search and a new route create many objects. They don't happen in every loop, but a long garbage
  collection can still delay the robot. Measure it on the robot controller.
- **Tight places in the DCMP Choreo paths.** In the simulator, the bumper gets as close as 0.3 inches to the wall and
  1.5 inches to the divider of the trench. Pure Pursuit gets as close to the wall.
- **Swerve and mecanum only** in the first version.

## 13. Decisions

1. **Choreo:** the repo owner has allowed this experiment. `PROJECTS.md`, `ARCHITECTURE.md` and `CLAUDE.md` still say
   that Choreo is on hold for everything else.
2. **Branch:** `aaryaman/pathing-lib`, named as `INSTRUCTIONS.md` asks.
3. **Pathfinding:** PathPlanner alpha 4.1 now, so that we have something to test. Look at the rewrite when it is
   released. Project 1 stays the fallback.
4. **First auto:** `CmdBordieAuto`, later. It is on the `Offseason` and `Simulation` branches and uses the library from
   before 2027, so it must be ported first.
5. **Bumps:** routes may cross them, so the map leaves them free. The simulator treats them as flat floor, so try it at
   low speed on the robot first.

## 14. To do

### On the robot
- [ ] Check the map with the field drawings
- [ ] Measure the robot's real speed and acceleration, and set them in Choreo and `DriveBase`
- [ ] Measure how long the searches take on the robot controller (`duration` in the data log)
- [ ] Measure how fast the robot can speed up while it turns, and set `JOIN_ACCELERATION` in `DriveBase`
- [ ] Try "Pathfind Drive" in Test mode at low speed, then raise it
- [ ] Compare with Pure Pursuit on the same path, several runs each
- [ ] Check that every auto sets its start pose (section 9)
- [ ] Once PhotonVision works: measure how far off the cameras are at the start positions, and set the tolerances in
  `FrcDisabled`

### Code
- [ ] Use it in an auto, then port `CmdBordieAuto`

### When new versions are released
- [ ] WPILib 2027: compile and run all tests again
- [ ] PathPlanner: replace the vendordep, look at the rewrite, check which way its +X points
- [ ] Choreo: replace the vendordep

### 2027 robot
- [ ] Use the field center: driver forward heading, pose alliance, new field numbers (section 5)
- [ ] Load a field center tag map on the vision computer, or convert the poses from several tags
