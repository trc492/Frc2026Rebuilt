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

import java.util.Arrays;
import java.util.Objects;
import java.util.concurrent.locks.LockSupport;
import java.util.stream.Stream;

import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import teamcode.FrcAuto;
import teamcode.Robot;
import trclib.pathdrive.TrcPath;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.pathdrive.TrcWaypoint;
import trclib.simulation.TrcSimDriveBase;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimMotor;
import trclib.simulation.TrcSimulator;

/**
 * This class runs whole autonomous modes on the simulated robot, one after the other in the same program and as fast as
 * the computer can. It plays the Driver Station, moves the clock and records what the robot really did.
 */
final class AutoRunner
{
    private static final int PACKET_PERIOD = 20;                // in msec
    private static final int DISABLED_TIME = 1000;              // in msec, before and after the autonomous
    private static final int AUTO_TIME = 20000;                 // in msec
    private static final int RUN_TIME = AUTO_TIME + 2*DISABLED_TIME;
    // The autonomous puts the robot at its start position just after it is enabled.
    private static final int START_POSE_TIME = 150;             // in msec
    private static final int DEVIATION_PERIOD = 10;             // in msec
    private static final int PRINT_PERIOD = 500;                // in msec
    // The main loop of the real time simulation wakes up this much late.
    private static final double MAX_COMMAND_DELAY = 0.002;      // in seconds

    /**
     * This class contains what happened in one autonomous.
     */
    static final class Result
    {
        // Where the robot really was, every millisecond from its start position on, in inches.
        final double[] x = new double[AUTO_TIME], y = new double[AUTO_TIME];
        int length = 0;
        // Time in seconds that the robot followed paths, and the average distance from their lines in inches.
        double pathTime = 0.0;
        double averageDeviation = 0.0;
        double maxDeviation = 0.0;
        // Length of all paths, and how far from their last waypoints the robot stopped following them, in inches.
        double pathLength = 0.0;
        double distanceLeft = 0.0;
        // Average difference between the heading of the robot and the one of its path in degrees.
        double averageHeadingError = 0.0;
        // Distance between the true position and the odometry at the end in inches.
        double odometryError = 0.0;
        double minBatteryVoltage = Double.POSITIVE_INFINITY;

        /**
         * This method calculates how far the given run ever got from the path of this one, no matter when.
         *
         * @param other specifies the other run.
         * @return distance in inches.
         */
        double getMaxDistance(Result other)
        {
            double maxSquare = 0.0;
            // Every 20 ms is enough for the other run, the robot moves at most a few inches in that time.
            for (int i = 0; i < other.length; i += 20)
            {
                double minSquare = Double.POSITIVE_INFINITY;
                for (int j = 0; j < length; j++)
                {
                    double dx = x[j] - other.x[i], dy = y[j] - other.y[i];
                    minSquare = Math.min(minSquare, dx*dx + dy*dy);
                }
                maxSquare = Math.max(maxSquare, minSquare);
            }
            return Math.sqrt(maxSquare);
        }   //getMaxDistance

        /**
         * This method calculates how far the given run ended from the end of this one.
         *
         * @param other specifies the other run.
         * @return distance in inches.
         */
        double getEndDistance(Result other)
        {
            return Math.hypot(x[length - 1] - other.x[other.length - 1], y[length - 1] - other.y[other.length - 1]);
        }   //getEndDistance

        @Override
        public String toString()
        {
            return String.format(
                "%.2f s on paths, stopped %.1f in before their ends, %.2f in off their lines on average and %.2f in " +
                "at most, heading %.1f deg off on average, odometry %.2f in off at the end, battery at least %.2f V",
                pathTime, distanceLeft, averageDeviation, maxDeviation, averageHeadingError, odometryError,
                minBatteryVoltage);
        }   //toString
    }   //class Result

    /**
     * This interface is called while the autonomous runs.
     */
    interface StepListener
    {
        /**
         * This method is called every millisecond. The robot is not at its start position in the first few.
         *
         * @param time specifies the time since the start of the autonomous in msec.
         */
        void step(int time);
    }   //interface StepListener

    private final Robot robot;
    private final TrcPurePursuitDrive purePursuitDrive;
    private final TrcSimMechanism[] mechanisms;
    private final double[] startPositions;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot, completely created.
     * @param alliance specifies the alliance, null to use the one of the dashboard.
     */
    AutoRunner(Robot robot, Alliance alliance)
    {
        this.robot = robot;
        purePursuitDrive = robot.robotBase.purePursuitDrive;
        // A subsystem that is turned off is null.
        mechanisms = Stream.of(
            robot.turret, robot.climber,
            robot.leftShooter != null? robot.leftShooter.getTiltMotor(): null,
            robot.rightShooter != null? robot.rightShooter.getTiltMotor(): null)
            .filter(Objects::nonNull).map(motor -> TrcSimulator.getMechanism(motor.toString()))
            .filter(Objects::nonNull).toArray(TrcSimMechanism[]::new);
        startPositions = Arrays.stream(mechanisms).mapToDouble(TrcSimMechanism::getPosition).toArray();

        FrcAuto.autoChoices.fetchChoices();
        if (alliance != null) FrcAuto.autoChoices.alliance = alliance;
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(
            FrcAuto.autoChoices.alliance == Alliance.RED? AllianceStationID.RED_1: AllianceStationID.BLUE_1);
        for (OpModeOption option : DriverStationSim.getOpModeOptions())
        {
            if (option.getMode() == RobotMode.AUTONOMOUS) DriverStationSim.setOpMode(option.id);
        }
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    }   //AutoRunner

    /**
     * This method runs one autonomous: disabled for 1 s, 20 s of autonomous, disabled again.
     *
     * @param seed specifies the seed of the timing variation, null for perfect timing. The same seed gives the same
     *        run.
     * @param print specifies true to print the position of the robot twice per second.
     * @return what the robot did.
     */
    Result run(Long seed, boolean print)
    {
        return run(seed, print, null);
    }   //run

    /**
     * This method runs one autonomous like the other run method, and calls a listener while it runs.
     *
     * @param seed specifies the seed of the timing variation, null for perfect timing.
     * @param print specifies true to print the position of the robot twice per second.
     * @param listener specifies the listener, null if none.
     * @return what the robot did.
     */
    Result run(Long seed, boolean print, StepListener listener)
    {
        Result result = new Result();
        TrcSimDriveBase driveBase = TrcSimulator.getDriveBase();
        TrcPath path = null;
        TrcWaypoint[] waypoints = null;
        double deviationSum = 0.0, headingErrorSum = 0.0;
        double[] errors = new double[2];
        double distanceLeft = 0.0;
        int numDeviations = 0;

        TrcSimMotor.setTimingVariation(seed, MAX_COMMAND_DELAY);
        for (int i = 0; i < mechanisms.length; i++) mechanisms[i].setState(startPositions[i], 0.0);

        for (int time = -DISABLED_TIME; time < RUN_TIME - DISABLED_TIME; time++)
        {
            boolean enabled = time >= 0 && time < AUTO_TIME;
            // The end of the autonomous opens the next log. Its name only has the real time in seconds, so it would be
            // the one that is still open.
            if (time == AUTO_TIME && TrcSimulator.isLogsEnabled())
            {
                LockSupport.parkNanos(1_100_000_000L);
            }
            if (time%PACKET_PERIOD == 0)
            {
                DriverStationSim.setEnabled(enabled);
                DriverStationSim.notifyNewData();
            }
            SimHooks.stepTiming(0.001);
            result.minBatteryVoltage = Math.min(result.minBatteryVoltage, TrcSimulator.getBatteryVoltage());
            if (enabled && listener != null) listener.step(time);
            if (!enabled || time < START_POSE_TIME) continue;

            TrcPose2d pose = driveBase.getPose();
            result.x[result.length] = pose.x;
            result.y[result.length++] = pose.y;
            TrcPath currPath = purePursuitDrive.getPath();
            if (currPath != path && path != null) result.distanceLeft += distanceLeft;
            if (currPath == null)
            {
                path = null;
            }
            else
            {
                result.pathTime += 0.001;
                if (currPath != path)
                {
                    // The path is relative to where the robot code thought the robot was when it started the path.
                    path = currPath;
                    waypoints = path.toAbsolute(robot.robotBase.driveBase.getFieldPosition()).getAllWaypoints();
                    for (int i = 1; i < waypoints.length; i++)
                    {
                        result.pathLength += waypoints[i].pose.distanceTo(waypoints[i - 1].pose);
                    }
                }
                distanceLeft = waypoints[waypoints.length - 1].pose.distanceTo(pose);
                if (time%DEVIATION_PERIOD == 0)
                {
                    getPathErrors(waypoints, pose, errors);
                    double deviation = errors[0];
                    deviationSum += deviation;
                    headingErrorSum += errors[1];
                    numDeviations++;
                    result.maxDeviation = Math.max(result.maxDeviation, deviation);
                }
            }

            if (time == AUTO_TIME - 1 || print && time%PRINT_PERIOD == 0)
            {
                TrcPose2d odometry = robot.robotBase.driveBase.getFieldPosition();
                result.odometryError = Math.hypot(pose.x - odometry.x, pose.y - odometry.y);
                if (print)
                {
                    SimMain.out.printf(
                        "SimAuto %5.2f true %7.2f %7.2f %7.2f odometry %7.2f %7.2f %7.2f battery %5.2f V%n",
                        time/1000.0, pose.x, pose.y, pose.angle, odometry.x, odometry.y, odometry.angle,
                        TrcSimulator.getBatteryVoltage());
                }
            }
        }
        if (numDeviations > 0)
        {
            result.averageDeviation = deviationSum/numDeviations;
            result.averageHeadingError = headingErrorSum/numDeviations;
        }

        return result;
    }   //run

    /**
     * This method calculates how far the robot is from the nearest point of the lines between the waypoints of a path,
     * and how much its heading differs from the one of the path there.
     *
     * @param waypoints specifies the waypoints with field positions.
     * @param pose specifies the position of the robot.
     * @param errors specifies the array for the results: the distance in inches and the heading error in degrees.
     */
    private static void getPathErrors(TrcWaypoint[] waypoints, TrcPose2d pose, double[] errors)
    {
        double minSquare = Double.POSITIVE_INFINITY;
        for (int i = 0; i < waypoints.length; i++)
        {
            TrcPose2d start = waypoints[Math.max(i - 1, 0)].pose, end = waypoints[i].pose;
            double dx = end.x - start.x, dy = end.y - start.y;
            double lengthSquare = dx*dx + dy*dy;
            double fraction = lengthSquare > 0.0?
                Math.clamp(((pose.x - start.x)*dx + (pose.y - start.y)*dy)/lengthSquare, 0.0, 1.0): 0.0;
            double xError = start.x + fraction*dx - pose.x, yError = start.y + fraction*dy - pose.y;
            double square = xError*xError + yError*yError;
            if (square < minSquare)
            {
                minSquare = square;
                double heading = start.angle + fraction*Math.IEEEremainder(end.angle - start.angle, 360.0);
                errors[1] = Math.abs(Math.IEEEremainder(heading - pose.angle, 360.0));
            }
        }
        errors[0] = Math.sqrt(minSquare);
    }   //getPathErrors

}   //class AutoRunner
