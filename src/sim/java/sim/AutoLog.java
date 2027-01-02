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

import org.wpilib.datalog.BooleanLogEntry;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.datalog.DoubleLogEntry;
import org.wpilib.datalog.StructArrayLogEntry;
import org.wpilib.datalog.StructLogEntry;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArraySubscriber;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import pathinglib.ChoreoPath;
import teamcode.FrcAuto;
import teamcode.FrcAuto.AutoStrategy;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.vision.Vision;
import trclib.pathdrive.TrcPath;
import trclib.pathdrive.TrcPose2d;
import trclib.simulation.TrcSimulator;

/**
 * This class runs the DCMP auto with its pure pursuit paths, with its Choreo trajectories, and with the optimized paths
 * if there are any (see PathOptimizer). It writes all into one WPILib data log with the same time, so AdvantageScope
 * can show them next to each other in 3D. All poses are measured from the right corner of the blue alliance wall in
 * meters, as AdvantageScope expects.
 */
final class AutoLog
{
    private static final String[] TRAJECTORIES = {"DcmpOutpostNeutral", "DcmpOutpostHub"};
    private static final int LOG_PERIOD = 10;       // in msec
    private static final int DRIVEN_PERIOD = 50;    // in msec
    // The auto puts the robot at its start position just after it is enabled.
    private static final int START_POSE_TIME = 50;  // in msec

    private final Robot robot;
    private final AutoRunner runner;
    private final StructArraySubscriber<Pose3d> components =
        NetworkTableInstance.getDefault().getStructArrayTopic("/TrcSimulation/Components", Pose3d.struct)
            .subscribe(new Pose3d[0]);
    private final StructArraySubscriber<Pose3d> leftTargets =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic(Vision.getTargetsTopic(Vision.leftShooterCamInfo), Pose3d.struct)
            .subscribe(new Pose3d[0]);
    private final StructArraySubscriber<Pose3d> rightTargets =
        NetworkTableInstance.getDefault()
            .getStructArrayTopic(Vision.getTargetsTopic(Vision.rightShooterCamInfo), Pose3d.struct)
            .subscribe(new Pose3d[0]);

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot, completely created.
     * @param runner specifies the object that runs the autonomous.
     */
    AutoLog(Robot robot, AutoRunner runner)
    {
        this.robot = robot;
        this.runner = runner;
    }   //AutoLog

    /**
     * This method runs the autos and writes the log.
     *
     * @param fileName specifies the log file.
     * @throws IOException if a trajectory can't be loaded or the log can't be written.
     */
    void write(String fileName) throws IOException
    {
        if (robot.trajectoryDrive == null)
        {
            throw new IllegalStateException("Turn on RobotParams.Preferences.useChoreoPaths first.");
        }

        try (DataLogWriter log = new DataLogWriter(fileName))
        {
            // The first autonomous after a restart goes slightly differently.
            choose(AutoStrategy.DCMP_AUTO);
            runner.run(null, null);
            record(log, "CurrentAuto", AutoStrategy.DCMP_AUTO, 0.02);
            record(log, "ChoreoAuto", AutoStrategy.DCMP_CHOREO_AUTO, 0.04);
            if (Files.exists(PathOptimizer.RESULT_FILE))
            {
                PathOptimizer.applyResult();
                record(log, "OptimizedAuto", AutoStrategy.DCMP_AUTO, 0.06);
            }
            log.flush();
        }
        PathingMain.out.println("SimLog: wrote " + Path.of(fileName).toAbsolutePath());
    }   //write

    /**
     * This method submits the choice of the next autonomous.
     *
     * @param strategy specifies the strategy.
     */
    private void choose(AutoStrategy strategy)
    {
        FrcAuto.autoChoices.strategy = strategy;
        ((FrcAuto) robot.getAutoMode()).loadPath();
    }   //choose

    /**
     * This method runs one autonomous and logs what the robot really does.
     *
     * @param log specifies the log.
     * @param name specifies the folder in the log.
     * @param strategy specifies the strategy.
     * @param pathHeight specifies how high the lines are drawn in meters, so that those of two autos don't overlap.
     * @throws IOException if a trajectory can't be loaded.
     */
    private void record(DataLogWriter log, String name, AutoStrategy strategy, double pathHeight)
        throws IOException
    {
        HolonomicTrajectory[] trajectories = new HolonomicTrajectory[TRAJECTORIES.length];
        for (int i = 0; i < trajectories.length; i++)
        {
            ChoreoPath path = ChoreoPath.load(TRAJECTORIES[i]);
            if (FrcAuto.autoChoices.alliance == Alliance.RED)
            {
                path = path.flipAlliance(RobotParams.Game.mirroredField);
            }
            trajectories[i] = path.trajectory();
        }

        StructLogEntry<Pose3d> pose = StructLogEntry.create(log, name + "/Robot", Pose3d.struct);
        StructLogEntry<Pose3d> plan = StructLogEntry.create(log, name + "/PlannedRobot", Pose3d.struct);
        StructArrayLogEntry<Pose3d> path = StructArrayLogEntry.create(log, name + "/Path", Pose3d.struct);
        // What the robot really drove, so the lines can be compared at any time.
        StructArrayLogEntry<Pose3d> driven = StructArrayLogEntry.create(log, name + "/DrivenPath", Pose3d.struct);
        List<Pose3d> drivenPoses = new ArrayList<>();
        StructArrayLogEntry<Pose3d> parts = StructArrayLogEntry.create(log, name + "/Components", Pose3d.struct);
        StructArrayLogEntry<Pose3d> leftTags = StructArrayLogEntry.create(
            log, name + "/LeftVisionTargets", Pose3d.struct);
        StructArrayLogEntry<Pose3d> rightTags = StructArrayLogEntry.create(
            log, name + "/RightVisionTargets", Pose3d.struct);
        DoubleLogEntry speed = new DoubleLogEntry(log, name + "/SpeedInPerSec");
        DoubleLogEntry error = new DoubleLogEntry(log, name + "/PositionErrorIn");
        DoubleLogEntry headingError = new DoubleLogEntry(log, name + "/HeadingErrorDeg");
        DoubleLogEntry battery = new DoubleLogEntry(log, name + "/BatteryVolts");
        BooleanLogEntry driving = new BooleanLogEntry(log, name + "/Driving");

        choose(strategy);
        runner.run(
            null,
            new AutoRunner.StepListener()
            {
                private TrcPose2d prevPose = null;
                private boolean wasDriving = false;
                private int leg = -1, legStart = 0, count = 0;
                private double errorSum = 0.0, maxError = 0.0, headingErrorSum = 0.0, maxHeadingError = 0.0;

                @Override
                public void step(int time)
                {
                    // Data log times are in nanoseconds, 0 means now.
                    long timestamp = time*1000000L + 1000L;
                    TrcPose2d robotPose = TrcSimulator.getDriveBase().getPose();
                    TrcPath currPath = robot.robotBase.purePursuitDrive.getPath();
                    boolean isDriving = robot.trajectoryDrive.isActive() || currPath != null;

                    if (isDriving != wasDriving)
                    {
                        driving.append(isDriving, timestamp);
                        if (isDriving)
                        {
                            leg++;
                            legStart = time;
                            path.append(
                                currPath != null?
                                    Arrays.stream(
                                        currPath.toAbsolute(robot.robotBase.driveBase.getFieldPosition())
                                            .getAllWaypoints())
                                        .map(waypoint -> toPose3d(waypoint.pose.toPose2d(), pathHeight))
                                        .toArray(Pose3d[]::new):
                                    trajectories[leg].getSamples().stream()
                                        .map(sample -> toPose3d(sample.pose, pathHeight)).toArray(Pose3d[]::new),
                                timestamp);
                        }
                        else
                        {
                            PathingMain.out.printf(
                                "SimLog %s leg %d: %.2f s to %.2f s, ended at %s%n",
                                name, leg + 1, legStart/1000.0, time/1000.0, robotPose);
                            if (count > 0)
                            {
                                PathingMain.out.printf(
                                    "SimLog %s leg %d: %.2f in off on average and %.2f in at most, heading %.1f deg " +
                                    "on average and %.1f deg at most%n",
                                    name, leg + 1, errorSum/count, maxError, headingErrorSum/count, maxHeadingError);
                            }
                            errorSum = maxError = headingErrorSum = maxHeadingError = 0.0;
                            count = 0;
                        }
                        wasDriving = isDriving;
                    }

                    if (robot.trajectoryDrive.isActive() && time >= START_POSE_TIME)
                    {
                        Pose2d planned = trajectories[leg].sampleAt((time - legStart)/1000.0).pose;
                        TrcPose2d target = TrcPose2d.fromPose2d(planned);
                        double distance = target.distanceTo(robotPose);
                        double turn = Math.abs(Math.IEEEremainder(target.angle - robotPose.angle, 360.0));

                        errorSum += distance;
                        maxError = Math.max(maxError, distance);
                        headingErrorSum += turn;
                        maxHeadingError = Math.max(maxHeadingError, turn);
                        count++;
                        if (time%LOG_PERIOD == 0)
                        {
                            plan.append(toPose3d(planned, 0.0), timestamp);
                            error.append(distance, timestamp);
                            headingError.append(turn, timestamp);
                        }
                    }

                    if (time%LOG_PERIOD == 0 && time >= START_POSE_TIME)
                    {
                        pose.append(toPose3d(robotPose.toPose2d(), 0.0), timestamp);
                        if (time%DRIVEN_PERIOD == 0) drivenPoses.add(toPose3d(robotPose.toPose2d(), pathHeight));
                        parts.append(components.get(), timestamp);
                        leftTags.append(leftTargets.get(), timestamp);
                        rightTags.append(rightTargets.get(), timestamp);
                        battery.append(TrcSimulator.getBatteryVoltage(), timestamp);
                        if (prevPose != null)
                        {
                            speed.append(prevPose.distanceTo(robotPose)*1000.0/LOG_PERIOD, timestamp);
                        }
                        prevPose = robotPose;
                    }
                }   //step
            });
        driven.append(drivenPoses.toArray(Pose3d[]::new), START_POSE_TIME*1000000L);
    }   //record

    /**
     * This method puts a pose on the field into the 3D view.
     *
     * @param pose specifies the pose.
     * @param height specifies the height above the carpet in meters.
     * @return the same pose in 3D.
     */
    private static Pose3d toPose3d(Pose2d pose, double height)
    {
        return new Pose3d(pose.getX(), pose.getY(), height, new Rotation3d(pose.getRotation()));
    }   //toPose3d

}   //class AutoLog
