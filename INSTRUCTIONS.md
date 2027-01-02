# Instructions for contributors

How to set up a PC, write code in your own library package, and verify it without a robot. The coding principles are
in `CLAUDE.md`, `ARCHITECTURE.md` explains how the code works, and `PROJECTS.md` has the projects to work on. Claude
reads `CLAUDE.md` by itself.

`mylib` stands for the name of your package, and `your-name` for your name. Replace both everywhere.

## 1. What you need

- **Windows PC with WPILib 2027.1-1.0-beta**, installed with its installer. It brings VS Code and Java 25. The
  simulator libraries of this version were checked for Windows only.
- **Claude Code, or the Claude desktop app, working in the repo folder on your PC.** Claude must be able to run
  commands there, so that it compiles and tests by itself. A chat with pasted code can't do that.
- **Git**, and a GitHub account with access to this repo.
- **Internet for the first build**, which downloads Gradle and the libraries.

## 2. Get the code and create your branch

Never work on `systemcore` directly. Create your own branch from it:

```
git clone --recurse-submodules -b systemcore https://github.com/trc492/Frc2026Rebuilt.git
cd Frc2026Rebuilt
git switch -c your-name/mylib
git push -u origin your-name/mylib
```

If you already have a clone, start with `git switch systemcore`, `git pull` and `git submodule update --init`.

- **One branch per topic.** Start the next topic from an up to date `systemcore`.
- **Get our changes often**, at least before every work session. Commit your work first, then:

```
git fetch
git merge origin/systemcore
git submodule update --init
```

- **Don't create a branch in `trclib`, `frclib` or `trclibsim`**, and never commit a change of these three folders.
  `git status` must not list them. If it does, `git submodule update --init --force` puts them back and discards the
  changes in them.
- Your code gets into `systemcore` only with a pull request that has been reviewed (section 7).

## 3. Set up your package

1. Create the folder `src/main/java/mylib`. Every file in it starts with `package mylib;`, or a package below it.
2. Tests go in `src/test/java/mylib`. Neither folder needs a change in `build.gradle`.
3. Keep the logic in classes that don't create hardware. Give them what they need in the constructor: a `TrcMotor`, a
   number, or a `DoubleSupplier` for a sensor value. Such a class can be tested on a PC, a class that creates a real
   motor can't.

## 4. Verify without a robot

Do these in order. Each one finds errors that the one before can't find.

| Step | Command | Finds |
| --- | --- | --- |
| Compile | `.\gradlew compileJava` | Methods that don't exist, wrong types |
| Unit tests | `.\gradlew test` | Wrong logic and math, angle wraparound, timeouts, cancel |
| Simulated mechanism, in a unit test | `.\gradlew test` | PID control, limits and sequences on a moving mechanism |
| Simulator | `.\gradlew run` | Mode changes, buttons, dashboard, driving, paths, whole autos |

Run the commands in the repo folder, in the terminal of the WPILib VS Code. They must use WPILib's Java 25. Another one,
e.g. Android Studio's, can compile, but tests and the simulator crash in `msvcp140.dll`. If Gradle can't find Java 25 or
crashes like that, set `JAVA_HOME` in the terminal first:
`$env:JAVA_HOME = "C:\Users\Public\wpilib\2027\jdk\25"`.

What works in this repo today:
- Compile and unit tests: `trclib`, `frclib`, `teamcode` and your package.
- PhotonVision is a beta version. The vision computers need the same version as `vendordeps/photonlib.json`, and an
  AprilTag map that is measured from the blue alliance wall. **The default map of PhotonVision 2027 is measured from the
  field center**: poses from several tags would then be half a field away and turned by 180 degrees. Check the robot
  pose on the dashboard before driving with vision.
- The simulator has a swerve drive base, a gyro and this robot's mechanisms (`teamcode/Simulation.java`). Its
  shooter cameras see the AprilTags with PhotonVision's own simulation, except in `tune`, `path`, `trajectory` and
  `pathing`, which test driving alone. It has no game pieces and no walls: the robot drives through everything, the
  cameras see through everything, and the wheels never slip.
- `.\gradlew run "-PsimAuto=fast"` runs one auto without a window in a few seconds. `search` instead of `fast` runs it
  many times with different timings, to see if it depends on perfect timing. `tune` tunes the Pure Pursuit drive. The
  code is in `src/sim`: `trclibsim` does the work, `SimMain` tells it about this robot. More options are described in
  `build.gradle`.
- In the simulator window, a SPARK MAX runs on REV's simulated firmware. The fast runs use `TrcSimMotor` for it, because
  the firmware is about 10 times slower. `-PsimRev=true` turns the firmware on.
- `src/main/AdvantageScope` has the robot model for AdvantageScope. The simulator publishes the poses of its moving
  parts at `/TrcSimulation/Components`.
- `/TrcSimulation/RobotPose` in NetworkTables is where the simulated robot really is. Compare it with the pose that the
  robot code calculates, e.g. on the field view of AdvantageScope.
- `/VisionTargets/<camera name>` has the AprilTags that a camera sees, on the real robot too. In the 3D field of
  AdvantageScope, drag it onto the robot as "Vision Target" to draw a line to each of them. Choose the coordinate system
  with the origin at the blue wall.

### What to test
Write the tests together with the code, not at the end. For every feature:
- the normal case
- the limits: zero, negative, empty, the ends of the travel, 350 to 10 degrees
- cancel in the middle, and starting again after a cancel
- a timeout: the thing it waits for never happens
- a sensor that has no value or a bad one
- both alliances, if it uses the field

**Check that a test can fail.** Break the code on purpose (e.g. remove the cancel), run the test, and see it fail. A
test that always passes is worth nothing. Calculate the expected value yourself. Don't get it from the code that is
tested.

**Don't change a test just to make it pass.** First find out which of the two is wrong, the test or the code.

## 5. Example: a test with a simulated turret

`TrcSimMotor` is used like a real motor, and `TrcSimMechanism` is the mechanism it moves: `createFlywheel`,
`createRotary` (turret), `createElevator` or `createArm`. The test also controls the time, so two seconds of movement
take a moment.

Save this as `src/test/java/mylib/SimTurretTest.java`, with our license header on top, and run `.\gradlew test`. If it
passes, your setup works.

```java
package mylib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;

import trclib.motor.TrcMotor;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimMotor;
import trclib.simulation.TrcSimulator;
import trclib.timer.TrcTimer;

/**
 * This class implements unit tests that move a simulated turret. The time is simulated too, so a test doesn't wait and
 * always gives the same result.
 */
public class SimTurretTest
{
    private static final double GEAR_RATIO  = 50.0;
    private static final double INERTIA     = 0.05;     //in kg*m^2
    private static final double FRICTION    = 0.2;      //in volts
    private static final double MIN_ANGLE   = -90.0;    //in degrees
    private static final double MAX_ANGLE   = 90.0;     //in degrees
    private static final double KP          = 4.0;      //in volts per motor rotation
    private static final double KD          = 0.05;     //in volts per motor rotation per second
    private static final double TOLERANCE   = 1.0;      //in degrees
    private static final double LOOP_PERIOD = 0.01;     //in seconds

    private long nanoTime;
    private TrcSimMechanism turret;
    private TrcSimMotor motor;

    /**
     * This method creates the simulated turret before each test.
     */
    @BeforeEach
    public void setUp()
    {
        nanoTime = 0;
        TrcTimer.setPlatformTimeSource(() -> nanoTime);
        turret = TrcSimMechanism.createRotary(
            DCMotor.getKrakenX60(1), GEAR_RATIO, INERTIA, MIN_ANGLE, MAX_ANGLE).setFriction(FRICTION);
        motor = new TrcSimMotor("turret", turret);
        motor.setBrakeModeEnabled(true);
        motor.setVoltageCompensationEnabled(12.0);
        motor.setPositionSensorScaleAndOffset(360.0/GEAR_RATIO, 0.0);
        motor.setPositionPidParameters(
            new TrcMotor.PidParams().setPidCoefficients(KP, 0.0, KD).setPidControlParams(TOLERANCE, false), null);
    }   //setUp

    /**
     * This method removes the simulated turret and uses the system time again.
     */
    @AfterEach
    public void tearDown()
    {
        motor.cancel();
        TrcSimulator.shutdown();
        TrcTimer.setPlatformTimeSource(null);
    }   //tearDown

    /**
     * This method advances the simulation, one robot loop at a time.
     *
     * @param seconds specifies the time to simulate in seconds.
     */
    private void run(double seconds)
    {
        int loops = (int) Math.round(seconds/LOOP_PERIOD);

        for (int i = 0; i < loops; i++)
        {
            nanoTime += Math.round(LOOP_PERIOD*1.0e9);
            TrcSimulator.update();
        }
    }   //run

    /**
     * This test checks that the turret gets to the target and stays there.
     */
    @Test
    public void movesToTarget()
    {
        motor.setPosition(null, 0.0, 45.0, true, null, null, 0.0);
        run(2.0);
        assertEquals(45.0, turret.getPosition(), TOLERANCE);
        assertEquals(45.0, motor.getPosition(), TOLERANCE);
    }   //movesToTarget

    /**
     * This test checks that cancel in the middle of a move stops the turret before the target.
     */
    @Test
    public void cancelStopsMove()
    {
        motor.setPosition(null, 0.0, 80.0, true, null, null, 0.0);
        run(0.05);
        assertTrue(turret.getVelocity() > 0.0, "the turret must be moving");
        motor.cancel();
        run(2.0);
        assertEquals(0.0, turret.getVelocity(), 0.1);
        assertTrue(turret.getPosition() < 75.0, "the turret must stop before the target");
    }   //cancelStopsMove

}   //class SimTurretTest
```

- `turret.getPosition()` is where the mechanism really is. `motor.getPosition()` is what the robot code thinks. Check
  both.
- The example doesn't run the robot's tasks. Tasks on the IO thread (`INPUT_TASK`, `OUTPUT_TASK`) run in a test after
  `TrcPeriodicThread.setRobotInitialized(true)`, in real time, so don't simulate the time in such a test. Tasks on the
  main thread run only if the test calls `TrcTaskMgr.executeTaskType` for them.
- A whole path can be driven in the simulator. For a unit test, keep the calculation in its own class and test that:
  give it a pose and a time, and check the velocities.

### Faster than real time
When the whole robot program runs in the simulator, its time can be stepped, so an auto takes seconds instead of 20
seconds. Do it on a thread of your own, never on the main robot thread:

```java
SimHooks.pauseTiming();
for (int i = 0; i < 2000; i++)
{
    // Runs one robot loop (10 msec) and waits until all threads of trclib are done with it.
    SimHooks.stepTiming(0.01);
}
SimHooks.resumeTiming();
```

Set the dashboard choices and press Submit before you pause, because the dashboard still runs in real time.

## 6. What a PC can't tell you

These need the robot: wiring, motor and sensor direction, gear ratios, mounting offsets, final PID gains, sensor
noise, real loop time, CAN traffic. The simulation assumes that all of it is right. So a feature that passes
everything here is **ready for a robot test**, not finished. Write down what has to be checked on the robot, in which
order, and start with low power.

## 7. Before the pull request

1. Merge the newest `systemcore` into your branch. Compile and run all tests again.
2. Go through the checklist at the end of `CLAUDE.md`.
3. Open a pull request on GitHub from your branch **into `systemcore`** (GitHub may suggest another branch, change
   it).
4. Write in it: what it does, how it was tested, what still needs the robot, and what you are unsure about.
5. Be ready to explain every line.

## 8. How to ask Claude

Start a session with something like this:

> Read CLAUDE.md, PROJECTS.md, INSTRUCTIONS.md and ARCHITECTURE.md. I want to work on project 1, step 1, in my package
> mylib. First show me which library and WPILib classes already do part of it, and propose the design. Explain your
> choices so I can explain them to somebody else. Don't write code until I agree.

After every change:

> Compile it and run the tests. Show me the results. Then tell me what was not tested and what needs the robot.

- "It should work" is not a result. Ask for the output of the command.
- If Claude wants to change `trclib` or `frclib`, stop it. Write down what is missing and ask the library author.
