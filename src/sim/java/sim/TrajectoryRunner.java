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
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;

import pathinglib.ChoreoPath;
import pathinglib.TrajectoryDrive;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.subsystems.DriveBase;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcField;
import trclib.simulation.TrcSimMotor;
import trclib.simulation.TrcSimulator;

/**
 * This class drives a Choreo trajectory on the simulated robot, and measures how far the robot really is from where it
 * should be at that time. It also checks that the drive ends the way it must.
 */
final class TrajectoryRunner
{
    private static final double[] SPEEDS = {0.5, 0.75, 1.0};    // fractions of the planned speed
    // The turning path at 75% speed, which this robot can drive.
    private static final String AUTO_FILE = "src/test/resources/pathinglib/slow_turning_test.traj";
    private static final double STRESS_SPEED = 0.75;
    // Clearly more than the heading error that cancels a drive.
    private static final double MIN_TURN = 80.0;                // in degrees
    private static final int TIMING_RUNS = 50;
    private static final int PACKET_PERIOD = 20;                // in msec
    private static final double TIMEOUT = 8.0;                  // in seconds

    private final Robot robot;
    private final TrcDriveBase driveBase;
    private final TrajectoryDrive trajectoryDrive;
    private int time = 0;                                       // in msec

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot, completely created.
     */
    TrajectoryRunner(Robot robot)
    {
        this.robot = robot;
        driveBase = robot.robotBase.driveBase;
        trajectoryDrive = new TrajectoryDrive(
            "simTrajectoryDrive", driveBase,
            DriveBase.RebuiltRobotInfo.trajectoryDriveParams);
    }   //TrajectoryRunner

    /**
     * This method runs all drives and checks.
     *
     * @param file specifies the .traj file. Not choreo_sample.traj, it is only for reading: its positions don't match
     *        its velocities. straight_test.traj is the same path, calculated by the Choreo version that we use.
     * @throws IOException if the file can't be loaded.
     */
    void run(String file) throws IOException
    {
        // An absolute path replaces the deploy folder.
        String absoluteFile = Path.of(file).toAbsolutePath().toString();
        HolonomicTrajectory blue = loadPath(absoluteFile, Alliance.BLUE);
        HolonomicTrajectory red = loadPath(absoluteFile, Alliance.RED);
        TrcPose2d redStart = robot.adjustPoseByAlliance(Alliance.RED, TrcPose2d.fromPose2d(blue.start().pose));

        check("red start matches the robot code",
            TrcPose2d.fromPose2d(red.start().pose).distanceTo(redStart) < 0.01 &&
            Math.abs(Math.IEEEremainder(red.start().pose.getRotation().getDegrees() - redStart.angle, 360.0)) < 0.01);
        // The robot must not do an autonomous of its own.
        FrcAuto.autoChoices.strategy = FrcAuto.AutoStrategy.DO_NOTHING;
        step(1000, false);
        step(500, true);

        for (double speed: SPEEDS)
        {
            Result blueResult =
                drive("blue at " + Math.round(speed*100.0) + "% speed", scaleSpeed(blue, speed), 0.0, 0.0, 0.0);
            Result redResult =
                drive("red at " + Math.round(speed*100.0) + "% speed", scaleSpeed(red, speed), 0.0, 0.0, 0.0);
            if (speed <= STRESS_SPEED)
            {
                check("both alliances follow it", blueResult.isGood() && redResult.isGood());
            }
        }

        checkEnds(scaleSpeed(blue, SPEEDS[0]));
        stress(scaleSpeed(blue, STRESS_SPEED));
        measureFieldCenter(absoluteFile);
        if (robot.trajectoryDrive != null)
        {
            for (Alliance alliance: Alliance.values()) checkAuto(alliance);
        }
        else
        {
            PathingMain.out.println("SimTrajectory: useChoreoPaths is off, the autonomous was not checked.");
        }
    }   //run

    /**
     * This method checks that the drive ends the way it must, and that the markers come in time.
     *
     * @param trajectory specifies the trajectory.
     */
    private void checkEnds(HolonomicTrajectory trajectory)
    {
        TrcEvent event = new TrcEvent("simTrajectoryEvent");
        TrajectoryDrive.Marker early = new TrajectoryDrive.Marker("early", 0.3, new TrcEvent("simEarly"));
        TrajectoryDrive.Marker late = new TrajectoryDrive.Marker("late", 1.0, new TrcEvent("simLate"));
        List<TrajectoryDrive.Marker> markers = List.of(early, late);

        prepare(trajectory, 0.0, 0.0);
        trajectoryDrive.start(null, trajectory, markers, event, TIMEOUT);
        step(290, true);
        boolean tooEarly = early.event().isSignaled();
        step(30, true);
        check("marker comes in time", !tooEarly && early.event().isSignaled() && !late.event().isSignaled());
        step(180, true);
        boolean wasMoving = getSpeed() > 10.0;
        trajectoryDrive.cancel(null);
        check("cancel stops the robot", wasMoving && isStopped() && event.isCanceled());
        check("cancel cancels the markers that are left", early.event().isSignaled() && late.event().isCanceled());

        prepare(trajectory, 0.0, 0.0);
        trajectoryDrive.start(null, trajectory, markers, event, 0.5);
        step(600, true);
        check("timeout stops the robot and signals", isStopped() && event.isSignaled() && late.event().isCanceled());

        prepare(trajectory, 60.0, 0.0);
        trajectoryDrive.start(null, trajectory, null, event, TIMEOUT);
        step(100, true);
        check("wrong start position cancels", isStopped() && event.isCanceled());
    }   //checkEnds

    /**
     * This method drives a trajectory with a wrong start, a push in the middle and different timing of the hardware.
     *
     * @param trajectory specifies the trajectory.
     */
    private void stress(HolonomicTrajectory trajectory)
    {
        for (double offset: new double[] {3.0, 6.0, 12.0, 20.0})
        {
            drive("start " + offset + " in off", trajectory, offset, 0.0, 0.0);
        }
        for (double turn: new double[] {5.0, 15.0, 45.0})
        {
            drive("start turned " + turn + " deg", trajectory, 0.0, turn, 0.0);
        }
        for (double push: new double[] {3.0, 6.0, 12.0, 20.0})
        {
            drive("pushed " + push + " in", trajectory, 0.0, 0.0, push);
        }

        double maxError = 0.0;
        int failures = 0;
        for (long seed = 1; seed <= TIMING_RUNS; seed++)
        {
            TrcSimMotor.setTimingVariation(seed, 0.002);
            Result result = drive(null, trajectory, 0.0, 0.0, 0.0);
            maxError = Math.max(maxError, result.maxError);
            if (!result.completed) failures++;
        }
        TrcSimMotor.setTimingVariation(null, 0.0);
        PathingMain.out.printf(
            "SimTrajectory %d runs with different timing: %.2f in off at most, %d did not finish%n",
            TIMING_RUNS, maxError, failures);
        check("timing doesn't matter", failures == 0 && maxError <= Result.MAX_ERROR);

        // Without a gyro, only a path that turns can go wrong.
        if (getMaxTurn(trajectory) >= MIN_TURN)
        {
            TrcEvent event = new TrcEvent("simTrajectoryEvent");
            prepare(trajectory, 0.0, 0.0);
            trajectoryDrive.start(null, trajectory, null, event, 0.0);
            for (int i = 0; i < 1000 && trajectoryDrive.isActive(); i++)
            {
                // The odometry of a robot without a gyro: the heading stays where it was.
                TrcPose2d pose = driveBase.getFieldPosition();
                pose.angle = trajectory.start().pose.getRotation().getDegrees();
                driveBase.setFieldPosition(pose);
                step(1, true);
            }
            check("frozen heading cancels", event.isCanceled() && isStopped());
        }
    }   //stress

    /**
     * This method calculates how far a trajectory turns away from its first heading.
     *
     * @param trajectory specifies the trajectory.
     * @return largest difference in degrees.
     */
    private static double getMaxTurn(HolonomicTrajectory trajectory)
    {
        Rotation2d startHeading = trajectory.start().pose.getRotation();
        double maxTurn = 0.0;

        for (HolonomicSample sample: trajectory.getSamples())
        {
            maxTurn = Math.max(maxTurn, Math.abs(sample.pose.getRotation().minus(startHeading).getDegrees()));
        }

        return maxTurn;
    }   //getMaxTurn

    /**
     * This method drives with the origin at the field center. The simulated robot doesn't care where the origin is.
     *
     * @param file specifies the .traj file.
     * @throws IOException if the file can't be loaded.
     */
    private void measureFieldCenter(String file) throws IOException
    {
        Field field = TrcField.getField();
        Pose3d origin = field.getOrigin();

        field.setOrigin(Field.OriginPosition.FIELD_CENTER);
        try
        {
            Result result = drive(
                "origin at field center", scaleSpeed(ChoreoPath.load(file).trajectory(), STRESS_SPEED),
                0.0, 0.0, 0.0);
            check("origin doesn't matter", result.isGood());
        }
        finally
        {
            field.setOrigin(origin);
        }
    }   //measureFieldCenter

    /**
     * This method runs the autonomous of the robot code that drives a Choreo file: to its end, stopped in the middle,
     * and with a missing file.
     *
     * @param alliance specifies the alliance.
     * @throws IOException if the file can't be loaded.
     */
    private void checkAuto(Alliance alliance) throws IOException
    {
        // An absolute path replaces the deploy folder.
        String file = Path.of(AUTO_FILE).toAbsolutePath().toString();
        HolonomicTrajectory trajectory = loadPath(file, alliance);
        TrcPose2d end = TrcPose2d.fromPose2d(trajectory.end().pose);

        chooseAuto(alliance, FrcAuto.AutoStrategy.TRAJECTORY_DRIVE, file);
        step(3000, true);
        double distance = TrcSimulator.getDriveBase().getPose().distanceTo(end);
        PathingMain.out.printf("SimTrajectory auto %s: ended %.2f in off%n", alliance, distance);
        check(alliance + " auto drives to the end", !robot.trajectoryDrive.isActive() && distance < 2.0);

        chooseAuto(alliance, FrcAuto.AutoStrategy.TRAJECTORY_DRIVE, file);
        step(700, true);
        boolean wasActive = robot.trajectoryDrive.isActive();
        chooseAuto(alliance, FrcAuto.AutoStrategy.DO_NOTHING, file);
        check(alliance + " auto is canceled by disabling", wasActive && isStopped());

        // Started by something other than an auto command, so only cancelDriveBase stops it.
        prepare(trajectory, 0.0, 0.0);
        robot.trajectoryDrive.start(null, trajectory, null, null, 0.0);
        step(500, true);
        wasActive = robot.trajectoryDrive.isActive();
        step(100, false);
        check("disabling cancels any trajectory drive", wasActive && !robot.trajectoryDrive.isActive() && isStopped());

        FrcAuto.autoChoices.startDelay = 1.0;
        chooseAuto(alliance, FrcAuto.AutoStrategy.TRAJECTORY_DRIVE, file);
        step(900, true);
        boolean tooEarly = robot.trajectoryDrive.isActive();
        step(300, true);
        check(alliance + " auto waits for the start delay", !tooEarly && robot.trajectoryDrive.isActive());
        FrcAuto.autoChoices.startDelay = 0.0;

        HolonomicTrajectory hub = loadPath("DcmpOutpostHub", alliance);
        chooseAuto(alliance, FrcAuto.AutoStrategy.DCMP_CHOREO_AUTO, file);
        step(16000, true);
        distance = TrcSimulator.getDriveBase().getPose().distanceTo(TrcPose2d.fromPose2d(hub.end().pose));
        PathingMain.out.printf("SimTrajectory DCMP Choreo auto %s: rolled %.2f in past the end%n", alliance, distance);
        // The path doesn't stop at its end, the robot rolls on.
        check(alliance + " DCMP Choreo auto drives to the end", isStopped() && distance < 40.0);
        // The robot only goes back by itself if it can find a way.
        if (robot.driverAlign != null)
        {
            // Somebody pushes the robot back to its own wall.
            double push = alliance == Alliance.BLUE? -48.0: 48.0;

            chooseAuto(alliance, FrcAuto.AutoStrategy.TRAJECTORY_DRIVE, file);
            step(700, true);
            push(push);
            step(8000, true);
            distance = TrcSimulator.getDriveBase().getPose().distanceTo(end);
            PathingMain.out.printf("SimTrajectory auto %s: ended %.2f in off after a push%n", alliance, distance);
            check(alliance + " auto drives to the end after a push", isStopped() && distance < 2.0);

            chooseAuto(alliance, FrcAuto.AutoStrategy.DCMP_CHOREO_AUTO, file);
            step(1800, true);
            push(push);
            step(18000, true);
            distance = TrcSimulator.getDriveBase().getPose().distanceTo(TrcPose2d.fromPose2d(hub.end().pose));
            PathingMain.out.printf(
                "SimTrajectory DCMP Choreo auto %s: rolled %.2f in past the end after a push%n", alliance, distance);
            check(alliance + " DCMP Choreo auto drives to the end after a push", isStopped() && distance < 40.0);
        }
        chooseAuto(alliance, FrcAuto.AutoStrategy.DCMP_CHOREO_AUTO, file);
        step(700, true);
        wasActive = robot.trajectoryDrive.isActive();
        chooseAuto(alliance, FrcAuto.AutoStrategy.DO_NOTHING, file);
        check(alliance + " DCMP Choreo auto is canceled by disabling", wasActive && isStopped());

        chooseAuto(alliance, FrcAuto.AutoStrategy.TRAJECTORY_DRIVE, "missing.traj");
        step(400, true);
        check(alliance + " auto with a missing file doesn't move", !robot.trajectoryDrive.isActive() && isStopped());
        chooseAuto(alliance, FrcAuto.AutoStrategy.DO_NOTHING, file);
    }   //checkAuto

    /**
     * This method loads a Choreo path for an alliance.
     *
     * @param name specifies the name of the path in Choreo, or the path of a .traj file.
     * @param alliance specifies the alliance.
     * @return trajectory for the alliance.
     * @throws IOException if the file can't be loaded.
     */
    private static HolonomicTrajectory loadPath(String name, Alliance alliance) throws IOException
    {
        ChoreoPath path = ChoreoPath.load(name);

        return (alliance == Alliance.RED? path.flipAlliance(RobotParams.Game.mirroredField): path).trajectory();
    }   //loadPath

    /**
     * This method disables the robot and submits the choices of the next autonomous.
     *
     * @param alliance specifies the alliance.
     * @param strategy specifies the strategy.
     * @param file specifies the path file.
     */
    private void chooseAuto(Alliance alliance, FrcAuto.AutoStrategy strategy, String file)
    {
        step(500, false);
        FrcAuto.autoChoices.alliance = alliance;
        FrcAuto.autoChoices.strategy = strategy;
        FrcAuto.autoChoices.pathFile = file;
        ((FrcAuto) robot.getAutoMode()).loadPath();
    }   //chooseAuto

    /**
     * This class contains what happened in one drive.
     */
    private record Result(double maxError, boolean completed)
    {
        // More than the robot is off at the speed that it can drive, in inches.
        private static final double MAX_ERROR = 6.0;

        /**
         * This method checks if the robot followed the trajectory to its end.
         *
         * @return true if it did, false otherwise.
         */
        boolean isGood()
        {
            return completed && maxError <= MAX_ERROR;
        }   //isGood

    }   //record Result

    /**
     * This method drives a trajectory and measures the tracking error.
     *
     * @param name specifies what is printed, null to print nothing.
     * @param trajectory specifies the trajectory.
     * @param offset specifies how far from the start the robot is in inches.
     * @param turn specifies how much the robot is turned at the start in degrees.
     * @param push specifies how far the robot is pushed sideways in the middle in inches.
     * @return what happened.
     */
    private Result drive(String name, HolonomicTrajectory trajectory, double offset, double turn, double push)
    {
        TrcEvent event = new TrcEvent("simTrajectoryEvent");
        double errorSum = 0.0, maxError = 0.0, headingErrorSum = 0.0, maxHeadingError = 0.0;
        int count = 0, duration = (int) Math.round(trajectory.duration()*1000.0), elapsed = 0;

        prepare(trajectory, offset, turn);
        trajectoryDrive.start(null, trajectory, null, event, TIMEOUT);
        while (trajectoryDrive.isActive() && elapsed < 10000)
        {
            step(1, true);
            elapsed++;
            if (elapsed == duration/2 && push != 0.0)
            {
                // The odometry is a bit behind a moving robot, so both are moved from where they are.
                TrcPose2d pose = TrcSimulator.getDriveBase().getPose(), odometry = driveBase.getFieldPosition();
                pose.y += push;
                odometry.y += push;
                TrcSimulator.getDriveBase().setPose(pose);
                driveBase.setFieldPosition(odometry);
            }
            if (elapsed <= duration)
            {
                TrcPose2d target = TrcPose2d.fromPose2d(trajectory.sampleAt(elapsed/1000.0).pose);
                TrcPose2d pose = TrcSimulator.getDriveBase().getPose();
                double error = target.distanceTo(pose);
                double headingError = Math.abs(Math.IEEEremainder(target.angle - pose.angle, 360.0));

                errorSum += error;
                headingErrorSum += headingError;
                maxError = Math.max(maxError, error);
                maxHeadingError = Math.max(maxHeadingError, headingError);
                count++;
            }
        }

        if (name != null)
        {
            PathingMain.out.printf(
                "SimTrajectory %s: %.2f in off on average and %.2f in at most, heading %.1f deg on average and " +
                "%.1f deg at most, ended %.2f in off after %.2f s of planned %.2f s, %s%n",
                name, errorSum/count, maxError, headingErrorSum/count, maxHeadingError,
                TrcPose2d.fromPose2d(trajectory.end().pose).distanceTo(TrcSimulator.getDriveBase().getPose()),
                elapsed/1000.0, trajectory.duration(), event.isSignaled()? "signaled": "CANCELED");
        }
        return new Result(maxError, event.isSignaled() && elapsed < TIMEOUT*1000.0);
    }   //drive

    /**
     * This method stops the robot and puts it at the start of a trajectory.
     *
     * @param trajectory specifies the trajectory.
     * @param offset specifies how far from the start in inches.
     * @param turn specifies how much the robot is turned in degrees.
     */
    private void prepare(HolonomicTrajectory trajectory, double offset, double turn)
    {
        TrcPose2d pose = TrcPose2d.fromPose2d(trajectory.start().pose);

        step(1000, true);
        pose.x += offset;
        pose.angle += turn;
        setPose(pose);
        step(100, true);
    }   //prepare

    /**
     * This method moves the robot by hand. Its odometry knows about it.
     *
     * @param pose specifies the new field pose.
     */
    private void setPose(TrcPose2d pose)
    {
        TrcSimulator.getDriveBase().setPose(pose);
        driveBase.setFieldPosition(pose);
    }   //setPose

    /**
     * This method pushes the robot along the field. Its odometry knows about it.
     *
     * @param distance specifies the distance in X direction in inches.
     */
    private void push(double distance)
    {
        TrcPose2d pose = TrcSimulator.getDriveBase().getPose();

        pose.x += distance;
        setPose(pose);
    }   //push

    /**
     * This method moves the clock.
     *
     * @param duration specifies the time in msec.
     * @param enabled specifies true if the robot is enabled, false if disabled.
     */
    private void step(int duration, boolean enabled)
    {
        for (int i = 0; i < duration; i++, time++)
        {
            if (time%PACKET_PERIOD == 0)
            {
                DriverStationSim.setEnabled(enabled);
                DriverStationSim.notifyNewData();
            }
            SimHooks.stepTiming(0.001);
        }
    }   //step

    /**
     * This method checks if the drive has ended and the robot comes to a stop.
     *
     * @return true if it is stopped, false otherwise.
     */
    private boolean isStopped()
    {
        step(1000, true);
        return !trajectoryDrive.isActive() && (robot.trajectoryDrive == null || !robot.trajectoryDrive.isActive()) &&
               getSpeed() < 0.5;
    }   //isStopped

    /**
     * This method returns how fast the simulated robot really moves.
     *
     * @return speed in inches per second.
     */
    private double getSpeed()
    {
        TrcPose2d pose = TrcSimulator.getDriveBase().getPose();

        step(50, true);
        return pose.distanceTo(TrcSimulator.getDriveBase().getPose())/0.05;
    }   //getSpeed

    /**
     * This method prints the result of a check and ends the program with an error if it failed.
     *
     * @param name specifies what is checked.
     * @param passed specifies true if it is as it must be, false otherwise.
     */
    private static void check(String name, boolean passed)
    {
        PathingMain.out.println("SimTrajectory check: " + name + ": " + (passed? "OK": "FAILED"));
        if (!passed) throw new IllegalStateException("Failed: " + name);
    }   //check

    /**
     * This method changes the speed of a trajectory. The way stays the same.
     *
     * @param trajectory specifies the trajectory.
     * @param scale specifies the fraction of the planned speed.
     * @return changed trajectory.
     */
    private static HolonomicTrajectory scaleSpeed(HolonomicTrajectory trajectory, double scale)
    {
        return new HolonomicTrajectory(
            trajectory.getSamples().stream().map(sample ->
                new HolonomicSample(
                    sample.time/scale, sample.pose,
                    new ChassisVelocities(
                        sample.velocity.vx*scale, sample.velocity.vy*scale, sample.velocity.omega*scale),
                    new ChassisAccelerations(
                        sample.acceleration.ax*scale*scale, sample.acceleration.ay*scale*scale,
                        sample.acceleration.alpha*scale*scale))).toList());
    }   //scaleSpeed

}   //class TrajectoryRunner
