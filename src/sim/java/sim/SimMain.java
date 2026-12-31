/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package sim;

import java.io.OutputStream;
import java.io.PrintStream;
import java.nio.file.Path;

import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.simulation.SimulatorJNI;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;

import frclib.motor.FrcMotorActuator;
import teamcode.Robot;
import trclib.simulation.TrcSimulator;

/**
 * This class runs the autonomous of the simulated robot faster than real time, without the simulator window. It is
 * started by "gradlew run" with one of these options (see build.gradle):
 * - -PsimAuto=fast: runs it once and prints where the robot was.
 * - -PsimAuto=search: runs it with different timings, to find out if it depends on perfect timing.
 * - -PsimAuto=tune: tunes the pure pursuit drive (see AutoTuner).
 * - -PsimAuto=path: moves the waypoints of the DCMP auto to make it faster (see PathOptimizer).
 * - -PsimAuto=trajectory: drives the Choreo trajectory -PsimTrajectory=<file> (see TrajectoryRunner).
 * - -PsimAuto=pathing: finds and drives routes, leaves trajectories and comes back (see PathingRunner).
 * - -PsimAuto=log: writes the DCMP auto with and without Choreo to logs/ChoreoAuto.wpilog (see AutoLog).
 * A SPARK MAX is a TrcSimMotor here because the simulated firmware of REV takes about 10 times longer than all the
 * rest. -PsimRev=true uses the firmware. The timing variation of search and tune doesn't reach it.
 */
public final class SimMain
{
    private static final long NANOS_PER_SECOND = 1_000_000_000L;
    private static final double MAX_FIRST_CHANGE = 3.0;             // in inches

    // The robot code prints too much for many runs, so they print here and the robot code doesn't.
    static final PrintStream out = System.out;
    private static volatile Robot robot;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private SimMain()
    {
    }   //SimMain

    /**
     * This method runs the autonomous as the options say, then ends the program.
     */
    private static void runAutos()
    {
        int exitCode = 1;
        try
        {
            // The robot is complete when WPILib starts its loop.
            SimHooks.waitForProgramStart();
            String mode = System.getProperty("simAuto");
            String alliance = System.getProperty("simAlliance");
            int numRuns = Integer.getInteger("simRuns", mode.equals("tune")? 160: 10);
            AutoRunner runner = new AutoRunner(
                robot, alliance != null? Alliance.valueOf(alliance.toUpperCase()): null);
            long startTime = System.nanoTime();

            switch (mode)
            {
                case "fast" -> out.println("SimAuto: " + runner.run(null, true));
                case "search" -> search(runner, numRuns);
                case "tune" ->
                {
                    // The first autonomous after a restart goes slightly differently, so it doesn't count.
                    runner.run(null, false);
                    new AutoTuner(robot, runner).tune(numRuns);
                }
                case "path" -> new PathOptimizer(robot, runner).optimize(
                    Integer.getInteger("simRuns", 1500), Integer.getInteger("simSeed", 1),
                    Path.of(System.getProperty("simResult", PathOptimizer.RESULT_FILE.toString())));
                case "trajectory" -> new TrajectoryRunner(robot).run(
                    System.getProperty("simTrajectory", "src/test/resources/pathinglib/turning_test.traj"));
                case "pathing" -> new PathingRunner(robot).run();
                case "log" -> new AutoLog(robot, runner).write("logs/ChoreoAuto.wpilog");
                default -> throw new IllegalArgumentException(
                    "simAuto must be fast, search, tune, path, trajectory, pathing or log: " + mode);
            }
            out.printf("Sim took %.1f s.%n", (System.nanoTime() - startTime)/1e9);
            exitCode = 0;
        }
        catch (Throwable e)
        {
            e.printStackTrace();
        }
        out.flush();
        // The threads of the robot code wait in simulated time, which has stopped, so a normal exit would wait forever.
        Runtime.getRuntime().halt(exitCode);
    }   //runAutos

    /**
     * This method compares runs that have different timings with a run that has perfect timing.
     *
     * @param runner specifies the object that runs the autonomous.
     * @param numRuns specifies the number of runs.
     */
    private static void search(AutoRunner runner, int numRuns)
    {
        // The first autonomous after a restart goes slightly differently from all others, so it doesn't count. If it
        // goes very differently, the autonomous changed a setting of the robot code that nothing changes back.
        AutoRunner.Result first = runner.run(null, false), perfect = runner.run(null, true);
        double change = perfect.getMaxDistance(first), maxOff = 0.0, maxEnd = 0.0;

        out.println("SimSearch run 1: " + perfect);
        if (change > MAX_FIRST_CHANGE)
        {
            out.printf(
                "SimSearch WARNING: the first autonomous after a restart goes %.1f in off this path. The autonomous " +
                "leaves a setting changed.%n", change);
        }

        for (int run = 2; run <= numRuns; run++)
        {
            AutoRunner.Result result = runner.run((long) run, false);
            double off = perfect.getMaxDistance(result), end = perfect.getEndDistance(result);
            maxOff = Math.max(maxOff, off);
            maxEnd = Math.max(maxEnd, end);
            out.printf(
                "SimSearch run %d: up to %.1f in off the path of run 1, ends %.1f in from it. %s%n",
                run, off, end, result);
        }
        out.printf(
            "SimSearch: up to %.1f in off the path of run 1, ends up to %.1f in from it.%n", maxOff, maxEnd);
    }   //search

    public static void main(String... args)
    {
        if (!"fast".equals(System.getProperty("simAuto")))
        {
            // Many runs: the robot code prints and logs nothing.
            System.setOut(new PrintStream(OutputStream.nullOutputStream()));
            TrcSimulator.setLogsEnabled(false);
        }
        // Every run is the same only if nothing runs before the clock stops, and if the clock starts at a whole second.
        // It starts at how long the computer is on, and the rounding of the fraction can change when a loop sees that a
        // waypoint is reached.
        HAL.initialize();
        SimHooks.pauseTiming();
        SimulatorJNI.stepTiming(NANOS_PER_SECOND - RobotController.getMonotonicTime()%NANOS_PER_SECOND);
        // WPILib exits with 0 if the robot code crashes. runAutos ends the program without running this.
        Runtime.getRuntime().addShutdownHook(new Thread(() -> Runtime.getRuntime().halt(1)));
        Thread thread = new Thread(SimMain::runAutos, "SimAutos");
        thread.setDaemon(true);
        thread.start();
        FrcMotorActuator.setRevFirmwareEnabled(Boolean.getBoolean("simRev"));
        RobotBase.startRobot(() -> robot = new Robot());
    }   //main

}   //class SimMain
