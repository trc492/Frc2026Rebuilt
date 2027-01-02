# Architecture

How the code of this robot is built, on WPILib 2027 and SystemCore. It describes what the code does today. The source
is the authority: if this page and the code disagree, trust the code and report it.

Related: `CLAUDE.md` has the coding principles, `PROJECTS.md` what to work on, `INSTRUCTIONS.md` how to set up a PC
and verify code without a robot.

## 1. The big picture

| Layer | Contains | Uses |
| --- | --- | --- |
| `teamcode` | This season's robot: subsystems, auto, tuned numbers | everything below |
| Contributed library | New library features in their own package | `trclib`, `frclib`, WPILib |
| `frclib` | FRC hardware: motor controllers, sensors, cameras, dashboard | `trclib`, WPILib, vendor libraries |
| `trclib` | Everything that isn't hardware specific, shared with FTC | WPILib |

The robot class is a chain. Each class adds its part:

- WPILib `OpModeRobot`: owns the main loop.
- `TrcRobot` (trclib): tasks, events, robot modes, logs, robot pose, alliance conversion, canceling everything.
- `FrcRobot` (frclib): the FRC drive base and dashboard.
- `Robot` (teamcode): creates the drive base, vision, subsystems, auto tasks and robot modes in its constructor.

**The idea behind everything: nothing waits.** An operation is started, returns right away, and signals an event when
it is done. Many operations run at the same time, and none blocks the loop.

## 2. Loops, tasks and threads

| Thread | Period | Runs |
| --- | --- | --- |
| Main robot thread | 10 ms | Robot modes, auto commands, auto tasks, gamepads |
| IO thread | 10 ms | Reading odometry and sensors, then drive and motor output |
| Standalone threads | own interval | Work that may take long, e.g. vision |

A class gets called periodically by creating a task with `TrcTaskMgr.createTask` and registering it for a task type:

| Task type | Thread | Typical use |
| --- | --- | --- |
| `PRE_PERIODIC_TASK` | main, before the robot mode | reading inputs, gamepads, triggers |
| `POST_PERIODIC_TASK` | main, after the robot mode | commands, auto tasks, sequencers |
| `INPUT_TASK` | IO, first | odometry, sensors, data log |
| `OUTPUT_TASK` | IO, after all input tasks | path following, software PID control |
| `STANDALONE_TASK` | its own | vision |
| `START_TASK`, `STOP_TASK` | main | once when a robot mode starts or stops |

- A task runs only while it is registered. Register it when the work starts, unregister it when it ends.
- `slowPeriodicLoop` is true every 50 ms on the main thread. Use it for what a human sees or does: sticks, dashboard.
- Main thread order: `PRE_PERIODIC` tasks, event callbacks, the robot mode, `POST_PERIODIC` tasks.
- An operation started on the main thread and running as an `OUTPUT_TASK` is used by two threads. Its shared state
  needs `synchronized`.

## 3. Events, state machines, commands and auto tasks

- **`TrcEvent`** tells that something is done. The caller creates it and passes it to the operation. The operation
  clears it at the start, then calls `signal()` when it is done or `cancel()` when it was canceled. The caller checks
  it, waits for it in a state machine, or sets a callback, which runs on the thread that set it.
- **`TrcStateMachine`** runs a sequence. A state starts an operation, then calls `sm.waitForEvents(nextState, event)`.
  In each loop, `checkReadyAndGetState()` returns the state when it is ready to run, or null while it is waiting. A
  canceled event also ends the wait, so check for it where it matters.
- **`TrcCommand`** is an autonomous strategy or a part of one (`teamcode/autocommands`, `trclib/command`). It runs by
  itself after `start()`. Create it once and reuse it. All commands are canceled when a robot mode ends.
- **`TrcAutoTask`** is an operation with several steps and subsystems that also works in TeleOp
  (`teamcode/autotasks`), e.g. finding a target, aiming and shooting. It takes the ownership of the subsystems it
  uses, and gives it back at the end.

### Ownership
A subsystem or the drive base can be used by one caller at a time (`TrcExclusiveSubsystem`). The caller passes its
name as `owner`:

- `acquireExclusiveAccess(owner)` takes it, `releaseExclusiveAccess(owner)` gives it back.
- While somebody owns it, a call with `owner` null does nothing, so the driver's sticks can't disturb an auto task. A
  call with the wrong owner does nothing either, and logs an error.
- With `owner` null and nobody owning it, the call works, but anybody can take over.

## 4. Subsystems and gamepads

- A subsystem extends `TrcSubsystem`. It has a `Params` class with its constants, creates its motors and sensors, and
  implements cancel, zero calibration, data log, dashboard status and tuning.
- It declares what a gamepad can do with it in two enums: `ButtonAction` and `AnalogAction`. `subsystemAction` and
  `subsystemControl` carry them out.
- `teamcode/gamepadprofiles` connects buttons and sticks to these actions. Each driver has a profile, selected on the
  dashboard.
- `TrcDriveSubsystem` is the same for the drive base: stick driving, slow drive, field oriented driving, heading lock.
- `TrcMotor` is the class for every motor. The hardware class (e.g. `FrcCANTalonFX`) only connects it to the motor
  controller.

## 5. Drive base and robot position

- `TrcDriveBase` is the drive base of any robot. `TrcSwerveDrive`, `TrcMecanumDrive` and `TrcDifferentialDrive` extend
  it, with WPILib's kinematics.
- **Drive** with `holonomicDrive(owner, x, y, turn, gyroAngle)`. The values are -1.0 to 1.0. X is forward, Y is left,
  turn is counterclockwise. With `gyroAngle` = the robot heading, X and Y are field directions. With null they are
  robot directions.
- **Velocity control:** in this repo it is on, so the values are velocities, not motor power. 1.0 is
  `getMaxWheelVelocity()` in inches per second for X and Y, and the max turn velocity (`setMaxTurnVelocity` of the
  robot info) in degrees per second for turn.
- **Robot position:** `getFieldPosition()` returns the pose (`TrcPose2d`, inches and degrees), `getFieldVelocity()`
  the velocity in field directions and `getRobotVelocity()` in robot directions. They return copies and can be called
  on any thread. The heading is continuous, it can be more than 360 degrees.
- **Odometry** is updated at the start of each IO loop. `TrcDriveBaseOdometry` is the interface of an odometry source:
  `TrcWheelOdometry` (wheels and IMU), or an odometry computer. Nothing else needs to know which one is used.
- **Vision** corrects the position through `TrcVisionLocalizer`. `OneShot` sets it once and can make the pose jump,
  `Continuous` keeps setting it, `Fused` blends it in slowly.

## 6. Path following

There are two separate jobs:
- **The planner decides the path:** which points to go through. Today the autos have their waypoints written in the
  code, and `TaskAutoPickup` uses the position of an object that vision found, in a straight line. A planner that
  finds a way around obstacles is the next step, see `PROJECTS.md`.
- **The follower drives the robot along the path.** It doesn't care where the path comes from, so there can be several
  planners.

### Path followers
**There can be several path followers.** `TrcPidDrive` and `TrcPurePursuitDrive` exist next to each other, and each
auto picks the one it needs. A new one is added next to them. It doesn't replace them, and the existing autos don't
change.

### What a path follower must provide
1. **An asynchronous start.** `startPath` prepares the drive, registers a task and returns right away. It never waits
   for the path.
2. **Completion by event.** The caller passes a `TrcEvent`, and the follower signals it when the path is done.

With these two it works with our state machines, commands and auto tasks. To be safe to use, it also needs:

3. **Cancel.** `cancel` stops the robot, unregisters the task and calls `cancel()` on the event. `isActive` tells if
   it is running.
4. **Ownership.** It takes an `owner` and passes it to every call of the drive base.
5. **A timeout.** A robot that is blocked never gets to the end of the path. After the timeout it stops and signals
   the event.

So a path library from somewhere else only needs a wrapper class: `startPath` creates and starts the task, the task
drives the path library forward in each loop until the path is done, then it signals the event.

### What it needs from the library
1. **Odometry**, to know where the robot is: `getFieldPosition()` and `getFieldVelocity()` of `TrcDriveBase`.
2. **Kinematics**, to move the robot: `holonomicDrive()` of `TrcDriveBase`. It turns the robot's movement into wheel
   commands, so a follower doesn't know the type of drive base and never commands a motor itself.

That is all. Don't create a second odometry, pose estimator or swerve kinematics, also if the path library brings its
own. Two of them would disagree about where the robot is.

### Example
The frame of a path follower. It compiles, and start, timeout, restart and cancel were tested. The algorithm is
missing. In real code, every public method also has Javadoc.

```java
package mylib;

import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

public class MyPathDrive
{
    private final TrcDriveBase driveBase;
    private final TrcTaskMgr.TaskObject driveTaskObj;
    private String owner = null;
    private TrcEvent completionEvent = null;
    private double timedOutTime = 0.0;

    public MyPathDrive(String instanceName, TrcDriveBase driveBase)
    {
        this.driveBase = driveBase;
        driveTaskObj = TrcTaskMgr.createTask(instanceName + ".driveTask", this::driveTask);
    }   //MyPathDrive

    // Returns right away. The path itself is a parameter too, prepared before the match.
    public synchronized void startPath(String owner, TrcEvent event, double timeout)
    {
        if (driveBase.validateOwnership(owner))
        {
            cancel(owner);
            this.owner = owner;
            completionEvent = event;
            if (event != null) event.clear();
            timedOutTime = timeout > 0.0? TrcTimer.getCurrentTime() + timeout: Double.POSITIVE_INFINITY;
            driveTaskObj.registerTask(TrcTaskMgr.TaskType.OUTPUT_TASK);
        }
    }   //startPath

    public synchronized boolean isActive()
    {
        return driveTaskObj.isRegistered();
    }   //isActive

    public synchronized void cancel(String owner)
    {
        if (isActive() && driveBase.validateOwnership(owner))
        {
            stop(false);
        }
    }   //cancel

    private void stop(boolean completed)
    {
        TrcEvent event = completionEvent;

        driveTaskObj.unregisterTask();
        driveBase.stop(owner);
        owner = null;
        completionEvent = null;
        if (event != null)
        {
            if (completed) event.signal(); else event.cancel();
        }
    }   //stop

    // Runs every 10 ms on the IO thread, right after the odometry is updated.
    private synchronized void driveTask(
        TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        // It may have been canceled by another thread just before this call.
        if (isActive())
        {
            TrcPose2d robotPose = driveBase.getFieldPosition();

            if (isPathDone(robotPose) || TrcTimer.getCurrentTime() >= timedOutTime)
            {
                stop(true);
            }
            else
            {
                // The path following algorithm goes here: compare robotPose with the path, calculate the powers.
                double xPower = 0.0, yPower = 0.0, turnPower = 0.0;
                // With the robot heading, X and Y are field directions. Without it, they are robot directions.
                driveBase.holonomicDrive(owner, xPower, yPower, turnPower, robotPose.angle);
            }
        }
    }   //driveTask

    private boolean isPathDone(TrcPose2d robotPose)
    {
        return false;
    }   //isPathDone

}   //class MyPathDrive
```

An auto uses it like the ones we have:

```java
myPathDrive.startPath(null, event, 5.0);
sm.waitForEvents(State.SHOOT, event);
```

`Robot` must cancel it together with the other drive operations, or it keeps driving when somebody calls `cancelAll`.
Override `cancelDriveBase` in `teamcode/Robot`:

```java
@Override
protected void cancelDriveBase()
{
    if (myPathDrive != null) myPathDrive.cancel(null);
    super.cancelDriveBase();
}   //cancelDriveBase
```

### Third party path libraries
As few third party dependencies as possible. Every library we depend on has to be updated for each WPILib version by
people we don't control. Look for a way in this order: WPILib, then our own code, then a third party library on the
robot.

**Choreo and other planning tools on the PC are on hold.** They calculate a fast path before the match. We first need
paths made during the match, which they can't do. If we use one later, only the tool on the PC is needed: WPILib's
`HolonomicTrajectory` can hold and sample its path, so no extra library is needed on the robot.

### Comparing two followers
Drive the same path with both on the robot, several runs each. Compare the time, the distance and heading error at the
end, the largest distance from the path, and how much the runs differ. A follower that is faster but misses the end
point isn't better.

## 7. Coordinates

- Inches, degrees, seconds. Robot: X forward, Y left, counterclockwise positive.
- Library default: WPILib's field frame, with the origin at the field center and X toward the blue alliance wall.
- **This robot is an exception.** `Robot` moves the origin to the right corner of the blue alliance wall, X away from
  that wall, because its poses and AprilTag maps were made that way. New robots use the field center.
- Autos write their poses for one alliance: BLUE on this robot, RED by default in the library (`setPoseAlliance`).
  `adjustPoseByAlliance` and `adjustPathByAlliance` convert them.

## 8. Robot modes

- `FrcAuto`, `FrcTeleOp`, `FrcTest` and `FrcDisabled` are created once at boot. `startMode`, `periodic` and `stopMode`
  are called for each run.
- Before the match, the driver sets the choices on the dashboard and presses Submit. The code then reads them.
- When a mode starts: logs are turned on, odometry starts, the pose from the end of Auto is kept for TeleOp.
- When a mode ends: `cancelAll` cancels commands, auto tasks, the drive base and all subsystems, in this order.

## 9. Logs and tuning

- **Trace log:** text, what the code decided and why. Written with a `TrcDbgTrace` tracer, one file per robot mode.
- **Data log:** numbers over time, for graphs in AdvantageScope. Every subsystem writes its values in `updateDataLog`.
- **Tuning:** `FrcTest` has a Tune Subsystem test. A subsystem offers tune items, and their parameters are edited on
  the dashboard. The operator loads them (AltFunc+Start), moves the item (Start, DpadUp, DpadDown) and stops it (Back).
  `TrcSubsystem` describes the steps. `DriveBase.X`, `.Y` and `.Turn` tune the Pure Pursuit drive: the robot moves!
  `DriveBase.Characterize` measures the drive velocity gains, `.SteerZero` calibrates the steer zeros and
  `.SteerManualTunePid` tunes the steering while the robot rolls. `TrcDriveSubsystem` describes them. While the robot
  drives by itself, any button of the driver stops it. `TrajectoryDrive.X`, `.Y` and `.Turn` tune the Choreo follower,
  see section 8 of `PATHINGLIB.md`.
- **Characterization:** a tune item with `.Characterize` at the end (e.g. `Shooter.TurretMotor.Characterize`) lets the
  robot measure the gains of a mechanism. Load it, then press Start: the mechanism moves by itself! Any button of either
  gamepad stops it. When it is done, the dashboard shows the item of the motor with the new gains, and Start tries them.
  Copy good gains to the code. A subsystem adds these items with `addCharacterization`.

## 10. Simulation

`TrcSimMotor` behaves like a motor with a smart controller, and `TrcSimMechanism` like the flywheel, turret, elevator
or arm it moves. `INSTRUCTIONS.md` has an example of a unit test.
`TrcSimMotor` also has the current limits and delays of the TalonFX and SPARK MAX firmware. `FrcSimSparkMax` runs REV's
simulated firmware instead (`FrcMotorActuator.setRevFirmwareEnabled`). `VendorMotorTest` in FrcTemplate's
`frclibtest` compares them with the vendors.

When the robot program runs in the simulator, `FrcMotorActuator`, `FrcSwerveBase` and `FrcRobotBase` create simulated
motors, steer encoders and a simulated gyro instead of the real ones. The rest of the robot code is the same.
- `TrcSimDriveBase` moves the robot when its wheels turn. It has a subclass for swerve, mecanum and differential drive.
  `TrcSimulator.getDriveBase().getPose()` is where the robot really is.
- `teamcode/Simulation.java` describes what the motors of this robot move. A motor that isn't listed spins freely.
- `TrcSimRobotModel` describes the moving parts of a robot model for the 3D view of AdvantageScope: the pivot of each
  part and the motor that moves it. `TrcRobot` publishes them at `/TrcSimulation/Components`.
- `trclibsim` runs whole autos faster than real time (`-PsimAuto`, see `INSTRUCTIONS.md`). It is a submodule in
  `src/sim/java`, so it never gets into the robot program. `src/sim/java/sim/SimMain.java` tells it about this robot.
- `TrcSimulator.setHardwareSimulated(false)` at the start of the `Robot` constructor creates the real motor objects
  instead, for a simulation with the vendor libraries.
- The threads and timers of `trclib` wait in WPILib's simulated time, so the time can be paused and stepped with
  `SimHooks`, also faster than real time. `INSTRUCTIONS.md` shows how. A thread that doesn't use `TrcPeriodicThread` or
  `TrcTimer` still runs in real time.
- The shooter cameras are simulated by PhotonVision's own simulation (`Simulation.addCameras`). They turn with the
  turret and see the AprilTags, so vision corrects the odometry as on the robot. There is no camera for fuel, and
  nothing blocks the view. The corners of a tag are calculated, not found in a picture: a detector, its decimate and
  its corner refinement only count through the corner error and the smallest tag size at the top of `Simulation`.
- There is no game piece, no wall and no wheel slip yet.

## 11. What is still changing

Don't build on these without asking:
- Vision: a camera manager shared by all robots is planned. PhotonVision is a beta version.
- `trclib` as a whole: rarely used features will be removed, and some algorithms, path following included, will be
  improved. Use the methods that `teamcode` uses today, they are the safest choice.
