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

import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.simulation.SimulatorJNI;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.RobotController;

import java.io.OutputStream;
import java.io.PrintStream;
import java.nio.file.Path;
import java.util.List;

import frclib.motor.FrcMotorActuator;
import teamcode.Robot;
import teamcode.Simulation;
import trclib.simulation.TrcSimulator;

/**
 * This class runs the simulated robot faster than real time, without the simulator window, to check PathingLib and the
 * paths of this robot. SimMain does fast, search and tune. This class is started by "gradlew run" with one of these
 * options (see build.gradle):
 * - -PsimAuto=path: moves the waypoints of the DCMP auto to make it faster (see PathOptimizer).
 * - -PsimAuto=trajectory: drives the Choreo trajectory -PsimTrajectory=<file> (see TrajectoryRunner).
 * - -PsimAuto=pathing: finds and drives routes, leaves trajectories and comes back (see PathingRunner).
 * - -PsimAuto=recovery: compares how time and path are balanced after a push, for each path (see PathingWeb).
 * - -PsimAuto=log: writes the DCMP auto with and without Choreo to logs/ChoreoAuto.wpilog (see AutoLog).
 * It starts the robot like TrcSimAutoProgram, which has no way to add options.
 */
public final class PathingMain
{
    private static final long NANOS_PER_SECOND = 1_000_000_000L;

    // The robot code prints too much for many runs, so they print here and the robot code doesn't.
    static final PrintStream out = System.out;
    private static volatile Robot robot;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private PathingMain()
    {
    }   //PathingMain

    /**
     * This method runs the autonomous as the option says, then ends the program.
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
            AutoRunner runner = new AutoRunner(
                alliance != null? Alliance.valueOf(alliance.toUpperCase()): null);
            long startTime = System.nanoTime();

            switch (mode)
            {
                case "path" -> new PathOptimizer(robot, runner).optimize(
                    Integer.getInteger("simRuns", 1500), Integer.getInteger("simSeed", 1),
                    Path.of(System.getProperty("simResult", PathOptimizer.RESULT_FILE.toString())));
                case "trajectory" -> new TrajectoryRunner(robot).run(
                    System.getProperty("simTrajectory", "src/test/resources/pathinglib/turning_test.traj"));
                case "pathing" -> new PathingRunner(robot).run();
                case "log" -> new AutoLog(robot, runner).write("logs/ChoreoAuto.wpilog");
                case "recovery" -> new PathingWeb(robot).printTable();
                case "web" -> new PathingWeb(robot).run();
                default -> throw new IllegalArgumentException(
                    "simAuto must be path, trajectory, pathing, recovery, log or web: " + mode);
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
     * This method is the main program.
     *
     * @param args specifies the command line arguments, not used.
     */
    public static void main(String... args)
    {
        // Many runs: the robot code prints and logs nothing.
        System.setOut(new PrintStream(OutputStream.nullOutputStream()));
        TrcSimulator.setLogsEnabled(false);
        // Every run is the same only if nothing runs before the clock stops, and if the clock starts at a whole second.
        // It starts at how long the computer is on, and the rounding of the fraction can change when a loop sees that a
        // waypoint is reached.
        HAL.initialize();
        SimHooks.pauseTiming();
        SimulatorJNI.stepTiming(NANOS_PER_SECOND - RobotController.getMonotonicTime()%NANOS_PER_SECOND);
        // WPILib exits with 0 if the robot code crashes. runAutos ends the program without running this.
        Runtime.getRuntime().addShutdownHook(new Thread(() -> Runtime.getRuntime().halt(1)));
        Thread thread = new Thread(PathingMain::runAutos, "SimAutos");
        thread.setDaemon(true);
        thread.start();
        FrcMotorActuator.setRevFirmwareEnabled(Boolean.getBoolean("simRev"));
        // These checks put the robot somewhere else and tell its odometry, so there is nothing to correct.
        if (List.of("path", "trajectory", "pathing").contains(System.getProperty("simAuto")))
        {
            Simulation.disableCameras();
        }
        RobotBase.startRobot(() -> robot = new Robot());
    }   //main

}   //class PathingMain
