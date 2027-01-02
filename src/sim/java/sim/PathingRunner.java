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
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import java.io.IOException;
import java.util.List;
import java.util.Random;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;

import pathinglib.ChoreoPath;
import pathinglib.PathingMgr;
import pathinglib.ResumePoint;
import pathinglib.RoutePlanner;
import pathinglib.TrajectoryDrive;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.subsystems.DriveBase;
import trclib.drivebase.TrcDriveBase;
import trclib.driverio.TrcDashboard;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcTaskMgr;
import trclib.simulation.TrcSimulator;
import trclib.subsystem.TrcDriveSubsystem;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;

/**
 * This class checks PathingMgr on the simulated robot: planned trajectories, routes around the hub, changing from one
 * to the other and back, and every way a request can end. The simulation has no walls, so it checks itself that the
 * robot stays away from the hubs.
 */
final class PathingRunner
{
    private static final int PACKET_PERIOD = 20;                // in msec
    private static final double TIMEOUT = 15.0;                 // in seconds
    private static final double MAX_END_ERROR = 2.0;            // in inches
    private static final double MIN_HUB_DISTANCE = 17.0;        // in inches, half of the robot
    private static final double HUB_HALF_SIZE = 23.76;          // in inches, from its AprilTags
    private static final TrcPose2d BLUE_HUB = RobotParams.Game.BLUE_HUB_POSE;
    private static final TrcPose2d IN_FRONT_OF_HUB = new TrcPose2d(100.0, BLUE_HUB.y, 0.0);
    private static final TrcPose2d BEHIND_HUB = new TrcPose2d(280.0, BLUE_HUB.y, 90.0);

    // The front bumper almost touches the hub, no route can go there.
    private static final TrcPose2d AT_HUB = new TrcPose2d(141.0, BLUE_HUB.y, 0.0);
    private static final TrcPose2d APPROACH_OFFSET = new TrcPose2d(-30.0, 0.0, 0.0);

    private final Robot robot;
    private final TrcDriveBase driveBase;
    private final PathingMgr pathingMgr;
    private final TrcDashboard dashboard = TrcDashboard.getInstance();
    private final TrcEvent event = new TrcEvent("simPathingEvent");
    private int time = 0;                                       // in msec
    private double minHubDistance = Double.POSITIVE_INFINITY;
    private double maxTuneError = 0.0;                          // in inches or degrees

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot, completely created.
     */
    PathingRunner(Robot robot)
    {
        this.robot = robot;
        driveBase = robot.robotBase.driveBase;
        pathingMgr = DriveBase.createPathingMgr(
            "simPathingMgr", driveBase,
            new TrajectoryDrive("simTrajectoryDrive", driveBase, DriveBase.RebuiltRobotInfo.trajectoryDriveParams),
            DriveBase.createPathingParams(DriveBase.RebuiltRobotInfo.JOIN_ACCELERATION), true);
    }   //PathingRunner

    /**
     * This method runs all checks.
     *
     * @throws IOException if the trajectory can't be loaded.
     */
    void run() throws IOException
    {
        // The robot must not do an autonomous of its own.
        FrcAuto.autoChoices.strategy = FrcAuto.AutoStrategy.DO_NOTHING;
        step(1000, false);
        step(100, true);
        pathingMgr.pathfindToPose(null, BEHIND_HUB, event, TIMEOUT);
        check("unknown pose is rejected", isRejected(PathingMgr.Result.POSE_UNKNOWN));

        HolonomicTrajectory trajectory = ChoreoPath.load("DcmpOutpostNeutral").trajectory();

        if (robot.trajectoryTuner != null) checkTuning();
        checkRoutes();
        checkMovingStart();
        checkMarkers();
        checkRejoin(trajectory);
        checkEnds(trajectory);
        checkOwnership(trajectory);
        checkFailures(trajectory);
        checkAutoRejoin(trajectory);
        PathingMain.out.printf("SimPathing: center of the robot at least %.1f in from a hub%n", minHubDistance);
        check("stays away from the hubs", minHubDistance >= MIN_HUB_DISTANCE);
        // These go to the hub, so they come last.
        checkAlign();
        if (robot.driverAlign != null) checkDriverAlign();
    }   //run

    /**
     * This method tunes the TrajectoryDrive of the robot like the operator does in Test mode.
     */
    private void checkTuning()
    {
        TrcPose2d start = new TrcPose2d(300.0, 80.0, 90.0);

        prepare(start);
        for (Tuning tuning: new Tuning[] {
                new Tuning("X", new TrcPose2d(300.0, 140.0, 90.0)),
                new Tuning("Y", new TrcPose2d(240.0, 80.0, 90.0)),
                new Tuning("Turn", new TrcPose2d(300.0, 80.0, 180.0))})
        {
            String item = robot.trajectoryTuner + "." + tuning.name;

            TrcSubsystem.loadTuneParams(item);
            double kp = dashboard.getNumber(TrcSubsystem.DBKEY_TUNE_KP, 0.0);
            boolean there = tune(TrcSubsystem.TuneAction.GoToTarget, item, tuning.target);
            double error = maxTuneError;
            boolean back = tune(TrcSubsystem.TuneAction.NextTargetDown, item, start);
            // With a much smaller gain the robot must follow worse, or the gain isn't used.
            dashboard.putNumber(TrcSubsystem.DBKEY_TUNE_KP, kp/10.0);
            tune(TrcSubsystem.TuneAction.GoToTarget, item, tuning.target);
            double errorWithSmallKp = maxTuneError;
            dashboard.putNumber(TrcSubsystem.DBKEY_TUNE_KP, kp);
            tune(TrcSubsystem.TuneAction.NextTargetDown, item, start);
            PathingMain.out.printf(
                "SimPathing tuning %s: Kp=%.1f error=%.2f, Kp=%.1f error=%.2f%n", tuning.name, kp, error, kp/10.0,
                errorWithSmallKp);
            check("tunes " + tuning.name, kp > 1.0 && there && back && errorWithSmallKp > error*1.1);
        }

        String item = robot.trajectoryTuner + ".X";
        TrcSubsystem.loadTuneParams(item);
        double kp = dashboard.getNumber(TrcSubsystem.DBKEY_TUNE_KP, 0.0);
        dashboard.putNumber(TrcSubsystem.DBKEY_TUNE_KP, 0.0);
        TrcSubsystem.performTuneAction(TrcSubsystem.TuneAction.Stop, item);
        robot.trajectoryTuner.updateParamsFromDashboard(item);
        // Loading shows the gain that is used.
        TrcSubsystem.loadTuneParams(item);
        check("a gain of 0 is not used", dashboard.getNumber(TrcSubsystem.DBKEY_TUNE_KP, 0.0) == kp);

        TrcSubsystem.performTuneAction(TrcSubsystem.TuneAction.GoToTarget, item);
        step(300, true);
        boolean owned = driveBase.getCurrentOwner() != null;
        boolean stopped = robot.robotDriveBase.stopTuneDriving();
        check(
            "a button of the driver stops tuning",
            owned && stopped && isStopped() && !robot.trajectoryDrive.isActive());
        check("tuning gives the drive base back", driveBase.getCurrentOwner() == null);

        TrcSubsystem.performTuneAction(TrcSubsystem.TuneAction.GoToTarget, item);
        step(300, true);
        step(200, false);
        check("disabling stops tuning", !robot.trajectoryDrive.isActive() && driveBase.getCurrentOwner() == null);
        check("tuning doesn't continue when enabled again", isStopped());

        driveBase.acquireExclusiveAccess("simOther");
        TrcSubsystem.performTuneAction(TrcSubsystem.TuneAction.GoToTarget, item);
        check("tuning respects another owner", !robot.trajectoryDrive.isActive());
        driveBase.releaseExclusiveAccess("simOther");
    }   //checkTuning

    /**
     * This class contains a tune item to check.
     *
     * @param name specifies the end of its name.
     * @param target specifies the field pose at its default target.
     */
    private record Tuning(String name, TrcPose2d target)
    {
    }   //record Tuning

    /**
     * This method moves a tune item and waits until it is done. It measures the largest error in the graph.
     *
     * @param action specifies the tune action.
     * @param item specifies the name of the tune item.
     * @param target specifies the field pose where it must go.
     * @return true if the robot is there, false otherwise.
     */
    private boolean tune(TrcSubsystem.TuneAction action, String item, TrcPose2d target)
    {
        TrcSubsystem.performTuneAction(action, item);
        maxTuneError = 0.0;
        step(20, true);
        for (int i = 0; i < 6000 && robot.trajectoryDrive.isActive(); i++)
        {
            step(1, true);
            TrcSubsystem.updateTuneGraph();
            maxTuneError = Math.max(
                maxTuneError,
                Math.abs(
                    dashboard.getNumber(TrcSubsystem.DBKEY_TUNE_GRAPH_INPUT, 0.0) -
                    dashboard.getNumber(TrcSubsystem.DBKEY_TUNE_GRAPH_TARGET, 0.0)));
        }
        step(300, true);
        TrcPose2d pose = getPose();

        return pose.distanceTo(target) < MAX_END_ERROR &&
               Math.abs(Math.IEEEremainder(pose.angle - target.angle, 360.0)) < 3.0;
    }   //tune

    /**
     * This method drives routes around the hub, also to a target that moves.
     */
    private void checkRoutes()
    {
        prepare(IN_FRONT_OF_HUB);
        pathingMgr.pathfindToPose(null, BEHIND_HUB, event, TIMEOUT);
        waitUntilDone("around the hub");
        check("drives around the hub", isAt(BEHIND_HUB));

        pathingMgr.pathfindToPose(null, new TrcPose2d(BEHIND_HUB.x, BEHIND_HUB.y, -90.0), event, TIMEOUT);
        waitUntilDone("turn in place");
        check("turns in place", isAt(new TrcPose2d(BEHIND_HUB.x, BEHIND_HUB.y, -90.0)));

        TrcPose2d target = new TrcPose2d(300.0, 60.0, 0.0);
        int searches = 0;
        prepare(IN_FRONT_OF_HUB);
        pathingMgr.pathfindToPose(null, target, event, TIMEOUT);
        for (int i = 0; i < 300 && pathingMgr.isActive(); i++)
        {
            // 20 in/s, slower than the robot.
            target.y += 0.2;
            if (pathingMgr.updateTarget(target)) searches++;
            step(10, true);
        }
        waitUntilDone("moving target, " + searches + " new searches");
        // It may stop short by the change that is ignored, and what the target moves in the last half second.
        check("follows a moving target", searches > 0 && searches <= 12 && getPose().distanceTo(target) < 20.0);
    }   //checkRoutes

    /**
     * This method searches a route while the robot still rolls in any direction at full speed.
     */
    private void checkMovingStart()
    {
        TrcPose2d target = new TrcPose2d(230.0, 60.0, 0.0);

        for (int direction = 0; direction < 360; direction += 90)
        {
            double angle = Math.toRadians(direction);

            prepare(new TrcPose2d(325.0, BLUE_HUB.y, 0.0));
            for (int i = 0; i < 60; i++)
            {
                driveBase.holonomicDrive(null, Math.cos(angle), Math.sin(angle), 0.0, 0.0);
                step(10, true);
            }
            pathingMgr.pathfindToPose(null, target, event, TIMEOUT);
            waitUntilDone("rolling in direction " + direction);
            check("starts while rolling in direction " + direction, isAt(target));
        }
    }   //checkMovingStart

    /**
     * This method checks that the marker handler of a path is called for each marker that the robot gets to.
     *
     * @throws IOException if the path can't be loaded.
     */
    private void checkMarkers() throws IOException
    {
        ChoreoPath path = ChoreoPath.load("DcmpOutpostNeutral");
        StringBuilder reached = new StringBuilder(), expected = new StringBuilder();

        for (int i = 0; i < path.markers().size(); i++) expected.append(i).append(path.markers().get(i).name());
        prepare(path.getStartPose());
        setMarkerHandler(path, (index, name) -> reached.append(index).append(name));
        pathingMgr.followTrajectory(null, path.trajectory(), path.markers(), event, TIMEOUT);
        waitUntilDone("path with markers " + expected);
        step(50, true);
        check("the handler is called at each marker", path.markers().size() > 1 && reached.compareTo(expected) == 0);

        reached.setLength(0);
        prepare(path.getStartPose());
        setMarkerHandler(path, (index, name) -> reached.append(index));
        pathingMgr.followTrajectory(null, path.trajectory(), path.markers(), event, TIMEOUT);
        step(300, true);
        pathingMgr.cancel();
        step(50, true);
        check("the handler isn't called for markers that are canceled", reached.toString().equals("0"));

        // A small push is corrected with a new trajectory, a big one with a way back. Both must keep the handler.
        reached.setLength(0);
        pathingMgr.setAutoRejoin(2, 3.0, null);
        prepare(path.getStartPose());
        setMarkerHandler(path, (index, name) -> reached.append(index).append(name));
        pathingMgr.followTrajectory(null, path.trajectory(), path.markers(), event, TIMEOUT);
        step(1000, true);
        push(-15.0);
        step(600, true);
        push(-40.0);
        waitUntilDone("path with markers and two pushes");
        step(50, true);
        check("the handler is called once at each marker after pushes", reached.compareTo(expected) == 0);
        pathingMgr.setAutoRejoin(0, 0.0, null);
    }   //checkMarkers

    /**
     * This method sets the marker handler of a path on the main robot thread, where robot code does it.
     *
     * @param path specifies the path.
     * @param handler specifies the handler.
     */
    private void setMarkerHandler(ChoreoPath path, ChoreoPath.MarkerHandler handler)
    {
        TrcTaskMgr.TaskObject taskObj = TrcTaskMgr.createTask(
            "simMarkerTask", (taskType, runMode, slowPeriodicLoop) -> path.setMarkerHandler(handler));

        taskObj.registerTask(TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
        step(50, true);
        taskObj.unregisterTask();
        step(50, true);
    }   //setMarkerHandler

    /**
     * This method leaves a Choreo trajectory for a target, and finishes it afterwards.
     *
     * @param trajectory specifies the trajectory.
     */
    private void checkRejoin(HolonomicTrajectory trajectory)
    {
        TrcPose2d detour = new TrcPose2d(330.0, 200.0, 45.0);
        TrcEvent detourEvent = new TrcEvent("simDetourEvent");
        TrajectoryDrive.Marker early = new TrajectoryDrive.Marker("early", 0.2, new TrcEvent("simEarly"));
        TrajectoryDrive.Marker late =
            new TrajectoryDrive.Marker("late", trajectory.duration() - 0.1, new TrcEvent("simLate"));
        List<TrajectoryDrive.Marker> markers = List.of(early, late);

        prepare(TrcPose2d.fromPose2d(trajectory.start().pose));
        pathingMgr.followTrajectory(null, trajectory, markers, event, TIMEOUT);
        waitUntilDone("whole Choreo trajectory");
        TrcPose2d end = getPose();
        check("drives a Choreo trajectory", pathingMgr.getResult() == PathingMgr.Result.COMPLETED);

        prepare(TrcPose2d.fromPose2d(trajectory.start().pose));
        pathingMgr.followTrajectory(null, trajectory, markers, event, TIMEOUT);
        step((int) (trajectory.duration()*400.0), true);
        ResumePoint resumePoint = pathingMgr.interruptWith(null, detour, detourEvent, TIMEOUT);
        double minSpeed = Double.POSITIVE_INFINITY;
        for (int i = 0; i < 4; i++) minSpeed = Math.min(minSpeed, getSpeed());
        check(
            "interrupt cancels the event and the robot keeps moving",
            resumePoint != null && event.isCanceled() && late.event().isCanceled() && early.event().isSignaled() &&
            minSpeed > 10.0);
        waitUntilDone("detour");
        check("detour gets to its target", detourEvent.isSignaled() && isAt(detour));

        pathingMgr.resume(null, resumePoint, event, TIMEOUT);
        waitUntilDone("rejoin and rest of the trajectory");
        check(
            "finishes the trajectory with its last marker",
            event.isSignaled() && late.event().isSignaled() &&
            pathingMgr.getResult() == PathingMgr.Result.COMPLETED && getPose().distanceTo(end) < 12.0);
    }   //checkRejoin

    /**
     * This method checks every way a request can end.
     *
     * @param trajectory specifies the trajectory.
     */
    private void checkEnds(HolonomicTrajectory trajectory)
    {
        for (int cancelTime: new int[] {0, 5, 40, 500})
        {
            prepare(IN_FRONT_OF_HUB);
            pathingMgr.pathfindToPose(null, BEHIND_HUB, event, TIMEOUT);
            step(cancelTime, true);
            pathingMgr.cancel();
            check("cancel after " + cancelTime + " ms", isRejected(PathingMgr.Result.CANCELED) && isStopped());
        }

        prepare(IN_FRONT_OF_HUB);
        pathingMgr.pathfindToPose(null, BEHIND_HUB, event, 0.8);
        step(900, true);
        check(
            "timeout signals and stops",
            event.isSignaled() && pathingMgr.getResult() == PathingMgr.Result.TIMED_OUT && isStopped());

        for (TrcPose2d target: new TrcPose2d[] {BLUE_HUB, new TrcPose2d(Double.NaN, 0.0, 0.0)})
        {
            pathingMgr.pathfindToPose(null, target, event, TIMEOUT);
            step(20, true);
            check("target " + target + " is rejected", isRejected(PathingMgr.Result.INVALID_TARGET) && isStopped());
        }

        // A bad target during a trajectory: the robot must not drive on without a request.
        prepare(TrcPose2d.fromPose2d(trajectory.start().pose));
        pathingMgr.followTrajectory(null, trajectory, null, null, TIMEOUT);
        step(500, true);
        pathingMgr.interruptWith(null, BLUE_HUB, event, TIMEOUT);
        step(20, true);
        check("interrupt with a bad target stops", isRejected(PathingMgr.Result.INVALID_TARGET) && isStopped());

        prepare(IN_FRONT_OF_HUB);
        pathingMgr.followTrajectory(null, trajectory, null, event, TIMEOUT);
        step(100, true);
        check("wrong start position is off path", isRejected(PathingMgr.Result.OFF_PATH) && isStopped());

        prepare(IN_FRONT_OF_HUB);
        pathingMgr.pathfindToPose(null, BEHIND_HUB, event, 0.0);
        step(500, true);
        step(100, false);
        check("disabling cancels", isRejected(PathingMgr.Result.CANCELED));
        check("nothing continues when enabled again", isStopped());
    }   //checkEnds

    /**
     * This method checks who may drive.
     *
     * @param trajectory specifies the trajectory.
     */
    private void checkOwnership(HolonomicTrajectory trajectory)
    {
        TrcEvent secondEvent = new TrcEvent("simSecondEvent");

        prepare(IN_FRONT_OF_HUB);
        pathingMgr.pathfindToPose(null, BEHIND_HUB, event, TIMEOUT);
        step(300, true);
        boolean started = pathingMgr.pathfindToPose(null, IN_FRONT_OF_HUB, secondEvent, TIMEOUT);
        check("second request is rejected", !started && secondEvent.isCanceled() && pathingMgr.isActive());
        boolean ignored = !driveBase.validateOwnership(null);
        waitUntilDone("with a second request");
        check("the first one continues, sticks are ignored", ignored && event.isSignaled() && isAt(BEHIND_HUB));
        check("ownership is released", driveBase.getCurrentOwner() == null);

        driveBase.acquireExclusiveAccess("simOther");
        pathingMgr.pathfindToPose(null, IN_FRONT_OF_HUB, event, TIMEOUT);
        check("other owner is respected", isRejected(PathingMgr.Result.NOT_OWNER) && isStopped());
        pathingMgr.pathfindToPose("simOther", IN_FRONT_OF_HUB, event, TIMEOUT);
        waitUntilDone("for an owner");
        check(
            "the owner can drive and keeps the ownership",
            isAt(IN_FRONT_OF_HUB) && "simOther".equals(driveBase.getCurrentOwner()));
        driveBase.releaseExclusiveAccess("simOther");

        prepare(TrcPose2d.fromPose2d(trajectory.start().pose));
        pathingMgr.followTrajectory(null, trajectory, null, event, TIMEOUT);
        step(300, true);
        ResumePoint resumePoint = pathingMgr.interruptWith("simOther", BEHIND_HUB, secondEvent, TIMEOUT);
        check(
            "only the owner can interrupt", resumePoint == null && secondEvent.isCanceled() && pathingMgr.isActive());
        pathingMgr.cancel();
    }   //checkOwnership

    /**
     * This method checks what happens if something is missing or goes wrong.
     *
     * @param trajectory specifies the trajectory.
     */
    private void checkFailures(HolonomicTrajectory trajectory)
    {
        TrcPose2d start = TrcPose2d.fromPose2d(trajectory.start().pose);

        prepare(start);
        pathingMgr.pathfindToPose(null, null, event, TIMEOUT);
        check("no target is rejected", isRejected(PathingMgr.Result.INVALID_TARGET));
        pathingMgr.resume(null, null, event, TIMEOUT);
        check("nothing to resume is rejected", isRejected(PathingMgr.Result.NOT_FOLLOWING));
        pathingMgr.followTrajectory(null, null, null, event, TIMEOUT);
        check("no trajectory is rejected", isRejected(PathingMgr.Result.NO_ROUTE));

        TrcEvent secondEvent = new TrcEvent("simSecondEvent");
        pathingMgr.followTrajectory(null, trajectory, null, event, TIMEOUT);
        step(500, true);
        ResumePoint resumePoint = pathingMgr.interruptWith(null, null, secondEvent, TIMEOUT);
        check(
            "the robot drives on without a target",
            resumePoint == null && secondEvent.isCanceled() && pathingMgr.isActive() && getSpeed() > 10.0);

        // Somebody pushes the robot away.
        for (double push: new double[] {30.0, -30.0, -48.0, -80.0})
        {
            prepare(start);
            pathingMgr.followTrajectory(null, trajectory, null, event, TIMEOUT);
            step(1500, true);
            TrcPose2d pose = getPose(), odometry = driveBase.getFieldPosition();
            pose.x += push;
            odometry.x += push;
            TrcSimulator.getDriveBase().setPose(pose);
            driveBase.setFieldPosition(odometry);
            step(20, true);
            check("a push of " + push + " in is off path", isRejected(PathingMgr.Result.OFF_PATH));
            pathingMgr.resume(null, pathingMgr.getResumePoint(), event, TIMEOUT);
            waitUntilDone("rejoin after a push of " + push + " in");
            check(
                "finishes the trajectory after a push of " + push + " in",
                pathingMgr.getResult() == PathingMgr.Result.COMPLETED && pathingMgr.getResumePoint() == null &&
                getPose().distanceTo(TrcPose2d.fromPose2d(trajectory.end().pose)) < 12.0);
        }

        // The hub is in the way, so the robot needs a route. It must not stop where the route ends. Missing the path
        // costs a lot, otherwise the robot would drive straight to its end.
        ResumePoint behindHub = new ResumePoint(trajectory, List.of(), trajectory.duration()/2.0);
        prepare(start);
        pathingMgr.followTrajectory(null, trajectory, null, event, TIMEOUT, 0.05);
        pathingMgr.cancel();
        prepare(IN_FRONT_OF_HUB);
        pathingMgr.resume(null, behindHub, event, TIMEOUT);
        int startTime = time;
        double minSpeed = Double.POSITIVE_INFINITY;
        while (pathingMgr.isActive() && time - startTime < 2500)
        {
            double speed = getSpeed();
            if (time - startTime > 700) minSpeed = Math.min(minSpeed, speed);
        }
        waitUntilDone("rejoin around the hub, slowest " + Math.round(minSpeed) + " in/s");
        check(
            "rejoins around the hub without stopping",
            pathingMgr.getResult() == PathingMgr.Result.COMPLETED && minSpeed > 10.0);

        // Cancel while the way back is being calculated.
        ResumePoint point = new ResumePoint(trajectory, List.of(), trajectory.duration()/2.0);
        prepare(IN_FRONT_OF_HUB);
        pathingMgr.resume(null, point, event, TIMEOUT);
        pathingMgr.cancel();
        check(
            "a canceled way back can be resumed",
            isRejected(PathingMgr.Result.CANCELED) && pathingMgr.getResumePoint() == point && isStopped());

        // A planner that never answers, and no timeout.
        AtomicBoolean isSlow = new AtomicBoolean(false);
        PathingMgr deadMgr = new PathingMgr(
            "simDeadMgr", driveBase, new TrajectoryDrive(
                "simDeadDrive", driveBase, DriveBase.RebuiltRobotInfo.trajectoryDriveParams),
            new RoutePlanner()
            {
                @Override
                public void startSearch(TrcPose2d startPose, TrcPose2d startVelocity, TrcPose2d targetPose)
                {
                }   //startSearch

                @Override
                public Status getStatus()
                {
                    return Status.SEARCHING;
                }   //getStatus

                @Override
                public HolonomicTrajectory getRoute()
                {
                    return null;
                }   //getRoute

                @Override
                public boolean isBlocked(double x, double y)
                {
                    try
                    {
                        // Much longer than a loop.
                        if (isSlow.getAndSet(false)) TrcTimer.sleepThread(300);
                    }
                    catch (InterruptedException e)
                    {
                        Thread.currentThread().interrupt();
                    }
                    return true;
                }   //isBlocked
            }, new PathingMgr.Params());
        deadMgr.pathfindToPose(null, BEHIND_HUB, event, 0.0);
        step(3000, true);
        check(
            "a dead planner ends the request",
            !deadMgr.isActive() && event.isCanceled() && deadMgr.getResult() == PathingMgr.Result.NO_ROUTE &&
            driveBase.getCurrentOwner() == null);

        isSlow.set(true);
        deadMgr.resume(null, point, event, 0.0);
        step(3000, true);
        check(
            "a slow calculation of the way back ends the request",
            !deadMgr.isActive() && event.isCanceled() && deadMgr.getResult() == PathingMgr.Result.NO_ROUTE &&
            deadMgr.getResumePoint() == point && driveBase.getCurrentOwner() == null);

        // TrajectoryDrive alone, as the autos use it.
        TrajectoryDrive.Marker marker = new TrajectoryDrive.Marker("marker", 0.1, new TrcEvent("simMarker"));
        TrajectoryDrive trajectoryDrive = new TrajectoryDrive(
            "simRefusedDrive", driveBase, DriveBase.RebuiltRobotInfo.trajectoryDriveParams);
        driveBase.acquireExclusiveAccess("simOther");
        trajectoryDrive.start(null, trajectory, List.of(marker), event, TIMEOUT);
        check(
            "a refused drive cancels its events",
            !trajectoryDrive.isActive() && event.isCanceled() && marker.event().isCanceled());
        driveBase.releaseExclusiveAccess("simOther");
    }   //checkFailures

    /**
     * This method checks that the robot goes back by itself after it was pushed, and when it must not.
     *
     * @param trajectory specifies the trajectory.
     */
    private void checkAutoRejoin(HolonomicTrajectory trajectory)
    {
        AtomicInteger earlyCount = new AtomicInteger(), lateCount = new AtomicInteger(), pushCount = new AtomicInteger();
        TrajectoryDrive.Marker early = new TrajectoryDrive.Marker("early", 0.2, new TrcEvent("simEarly"));
        TrajectoryDrive.Marker late =
            new TrajectoryDrive.Marker("late", trajectory.duration() - 0.1, new TrcEvent("simLate"));
        List<TrajectoryDrive.Marker> markers = List.of(early, late);
        TrcPose2d start = TrcPose2d.fromPose2d(trajectory.start().pose);

        pathingMgr.setAutoRejoin(2, 3.0, pushCount::incrementAndGet);
        // The timeout is shorter than the drive with two pushes, so it only gets there with the extra time.
        prepare(start);
        early.event().clear();
        late.event().clear();
        pathingMgr.followTrajectory(null, trajectory, markers, event, trajectory.duration() + 0.5);
        step(1500, true);
        push(-40.0);
        step(1500, true);
        push(40.0);
        while (pathingMgr.isActive() && !event.isCanceled())
        {
            if (early.event().isSignaled())
            {
                earlyCount.incrementAndGet();
                early.event().clear();
            }
            if (late.event().isCanceled()) lateCount.incrementAndGet();
            step(5, true);
        }
        check(
            "goes back by itself after two pushes",
            pathingMgr.getResult() == PathingMgr.Result.COMPLETED && event.isSignaled() && pushCount.get() == 2 &&
            getPose().distanceTo(TrcPose2d.fromPose2d(trajectory.end().pose)) < 12.0);
        check(
            "markers survive a push and come once",
            earlyCount.get() == 1 && lateCount.get() == 0 && late.event().isSignaled());

        prepare(start);
        pathingMgr.followTrajectory(null, trajectory, markers, event, TIMEOUT);
        for (int i = 0; i < 3; i++)
        {
            step(1000, true);
            // The last push goes away from the hub, or the robot would be put into it.
            push(i == 0? -40.0: 40.0);
        }
        step(50, true);
        check(
            "gives up after the last try and cancels the markers",
            isRejected(PathingMgr.Result.OFF_PATH) && late.event().isCanceled() && isStopped());

        prepare(IN_FRONT_OF_HUB);
        pathingMgr.pathfindToPose(null, BEHIND_HUB, event, TIMEOUT);
        step(1200, true);
        push(-40.0);
        waitUntilDone("push on a route");
        check("finds a new route after a push", isAt(BEHIND_HUB));

        // The small push starts a new trajectory, and the large one comes right after that.
        prepare(start);
        pathingMgr.followTrajectory(null, trajectory, markers, event, TIMEOUT);
        step(1000, true);
        push(-15.0);
        step(100, true);
        boolean corrected = pathingMgr.getTrajectory() != trajectory;
        push(-30.0);
        waitUntilDone("push right after a correction");
        check(
            "goes back after a push right after a correction",
            corrected && pathingMgr.getResult() == PathingMgr.Result.COMPLETED);

        prepare(new TrcPose2d(start.x + 60.0, start.y + 60.0, start.angle));
        pathingMgr.followTrajectory(null, trajectory, markers, event, TIMEOUT);
        step(300, true);
        check("doesn't go to a trajectory from a wrong start", isRejected(PathingMgr.Result.OFF_PATH) && isStopped());

        prepare(start);
        pathingMgr.followTrajectory(null, trajectory, markers, event, TIMEOUT);
        step(1000, true);
        push(-40.0);
        step(15, true);
        pathingMgr.cancel();
        check(
            "cancel while going back stops",
            isRejected(PathingMgr.Result.CANCELED) && late.event().isCanceled() &&
            pathingMgr.getResumePoint() != null && isStopped());
        pathingMgr.setAutoRejoin(0, 0.0, null);
    }   //checkAutoRejoin

    /**
     * This method drives to a target next to the hub, where no route can go.
     */
    private void checkAlign()
    {
        prepare(BEHIND_HUB);
        pathingMgr.pathfindToPose(null, AT_HUB, event, TIMEOUT);
        step(20, true);
        check("no route goes to the hub", isRejected(PathingMgr.Result.INVALID_TARGET));
        for (TrcPose2d start: new TrcPose2d[] {
                BEHIND_HUB, new TrcPose2d(70.0, 60.0, 90.0), new TrcPose2d(120.0, 156.0, 8.0)})
        {
            prepare(start);
            pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
            check("aligns from " + start, waitUntilAligned("align", AT_HUB));
        }

        // The driver is still moving. A robot that is too fast to stop must not go straight to the target.
        for (double speed: new double[] {0.2, 1.0})
        {
            prepare(new TrcPose2d(speed < 1.0? 95.0: 60.0, AT_HUB.y, 0.0));
            for (int i = 0; i < 40; i++)
            {
                driveBase.holonomicDrive(null, speed, 0.0, 0.0, 0.0);
                step(10, true);
            }
            pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
            check("aligns while rolling at power " + speed, waitUntilAligned("rolling align", AT_HUB));
        }

        // The target is measured again during the approach, and it isn't where it was.
        TrcPose2d movedTarget = new TrcPose2d(AT_HUB.x - 2.0, AT_HUB.y + 2.0, 2.0);
        prepare(new TrcPose2d(111.0, AT_HUB.y, 0.0));
        pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
        step(500, true);
        for (int i = 0; i < 100 && pathingMgr.isActive(); i++)
        {
            pathingMgr.updateTarget(movedTarget);
            step(10, true);
        }
        check("follows a target that moves a bit", waitUntilAligned("moved target", movedTarget));

        // A camera measures the target a bit differently in every frame. The robot must still get done.
        Random random = new Random(1);
        int startTime = time;
        prepare(new TrcPose2d(70.0, 60.0, 90.0));
        pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
        while (pathingMgr.isActive() && time - startTime < 20000)
        {
            pathingMgr.updateTarget(
                new TrcPose2d(
                    AT_HUB.x + 0.3*random.nextGaussian(), AT_HUB.y + 0.3*random.nextGaussian(),
                    AT_HUB.angle + 0.5*random.nextGaussian()));
            step(10, true);
        }
        pathingMgr.updateTarget(new TrcPose2d(Double.NaN, 0.0, 0.0));
        check("aligns to a target with noise", event.isSignaled() && waitUntilAligned("noisy target", AT_HUB));

        // A camera corrects the position of the robot by several inches.
        prepare(new TrcPose2d(111.0, AT_HUB.y, 0.0));
        pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
        step(300, true);
        TrcPose2d odometry = driveBase.getFieldPosition(), pose = getPose();
        pose.y += 4.0;
        odometry.y += 4.0;
        TrcSimulator.getDriveBase().setPose(pose);
        driveBase.setFieldPosition(odometry);
        check("corrects an error to the side", waitUntilAligned("corrected position", AT_HUB));

        // A push to the side close to the hub: the robot must back out instead of sliding along the hub.
        for (int rejoins = 0; rejoins <= 1; rejoins++)
        {
            pathingMgr.setAutoRejoin(rejoins, 3.0, null);
            prepare(new TrcPose2d(111.0, AT_HUB.y, 0.0));
            pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
            while (pathingMgr.isActive() && getPose().x < AT_HUB.x - 5.0) step(1, true);
            pose = getPose();
            odometry = driveBase.getFieldPosition();
            pose.y += 10.0;
            odometry.y += 10.0;
            TrcSimulator.getDriveBase().setPose(pose);
            driveBase.setFieldPosition(odometry);
            if (rejoins == 0)
            {
                step(150, true);
                check("a push during the approach is off path", isRejected(PathingMgr.Result.OFF_PATH) && isStopped());
            }
            else
            {
                double minX = Double.POSITIVE_INFINITY;
                startTime = time;
                while (pathingMgr.isActive() && time - startTime < 1500)
                {
                    step(1, true);
                    minX = Math.min(minX, getPose().x);
                }
                check("backs out after a push", waitUntilAligned("push", AT_HUB) && minX < AT_HUB.x - 15.0);
            }
        }
        // A push that only turns the robot close to the hub: it must not turn there, a corner would hit the hub.
        pathingMgr.setAutoRejoin(1, 3.0, null);
        prepare(new TrcPose2d(111.0, AT_HUB.y, 0.0));
        pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
        while (pathingMgr.isActive() && getPose().x < AT_HUB.x - 5.0) step(1, true);
        pose = getPose();
        odometry = driveBase.getFieldPosition();
        pose.angle += 30.0;
        odometry.angle += 30.0;
        TrcSimulator.getDriveBase().setPose(pose);
        driveBase.setFieldPosition(odometry);
        double turnedMinX = Double.POSITIVE_INFINITY;
        startTime = time;
        while (pathingMgr.isActive() && time - startTime < 1500)
        {
            step(1, true);
            turnedMinX = Math.min(turnedMinX, getPose().x);
        }
        check("backs out after it was turned", waitUntilAligned("turned", AT_HUB) && turnedMinX < AT_HUB.x - 15.0);
        pathingMgr.setAutoRejoin(0, 0.0, null);

        prepare(new TrcPose2d(111.0, AT_HUB.y, 0.0));
        pathingMgr.alignToPose(null, AT_HUB, APPROACH_OFFSET, event, TIMEOUT);
        step(600, true);
        pathingMgr.cancel();
        check("cancel during the approach", isRejected(PathingMgr.Result.CANCELED) && isStopped());
        pathingMgr.alignToPose(null, null, APPROACH_OFFSET, event, TIMEOUT);
        check("no target to align to is rejected", isRejected(PathingMgr.Result.INVALID_TARGET));
        pathingMgr.alignToPose(null, new TrcPose2d(Double.NaN, 0.0, 0.0), APPROACH_OFFSET, event, TIMEOUT);
        step(20, true);
        check("invalid target to align to is rejected", isRejected(PathingMgr.Result.INVALID_TARGET) && isStopped());
    }   //checkAlign

    /**
     * This method checks how the driver starts and ends the drive to the climb position, for both alliances.
     */
    private void checkDriverAlign()
    {
        for (Alliance alliance: new Alliance[] {Alliance.BLUE, Alliance.RED})
        {
            TrcPose2d start = robot.adjustPoseByAlliance(alliance, new TrcPose2d(100.0, 250.0, 0.0));
            TrcPose2d target = robot.adjustPoseByAlliance(alliance, RobotParams.Game.BLUE_DEPOT_CLIMB_POSE);

            FrcAuto.autoChoices.alliance = alliance;
            prepare(start);
            robot.robotDriveBase.startClimbAlign();
            int startTime = time;
            while (robot.pathingMgr.isActive() && time - startTime < 10000) step(1, true);
            check(
                alliance + " driver aligns to climb",
                robot.pathingMgr.getResult() == PathingMgr.Result.COMPLETED && getPose().distanceTo(target) < 1.0 &&
                driveBase.getCurrentOwner() == null);
            robot.driverAlign.cancel();
        }

        // The stick is still moved when the driver presses the button.
        prepare(IN_FRONT_OF_HUB);
        robot.robotDriveBase.startClimbAlign();
        moveStick(1.0);
        boolean ignored = robot.pathingMgr.isActive();
        moveStick(0.0);
        boolean continues = robot.pathingMgr.isActive();
        moveStick(1.0);
        check(
            "moving the stick again ends the alignment",
            ignored && continues && !robot.pathingMgr.isActive() && driveBase.getCurrentOwner() == null);

        prepare(IN_FRONT_OF_HUB);
        robot.robotDriveBase.startClimbAlign();
        step(500, true);
        robot.driverAlign.cancel();
        check("releasing the button ends the alignment", !robot.pathingMgr.isActive() && isStopped());

        // Something else uses PathingMgr after the robot has lined up, e.g. an auto-assist task.
        robot.robotDriveBase.startClimbAlign();
        for (int i = 0; i < 10000 && robot.pathingMgr.isActive(); i++) step(1, true);
        robot.pathingMgr.pathfindToPose(null, BEHIND_HUB, event, TIMEOUT);
        moveStick(0.0);
        moveStick(1.0);
        robot.driverAlign.cancel();
        check("a finished alignment doesn't cancel others", robot.pathingMgr.isActive());
        robot.robotDriveBase.startClimbAlign();
        robot.driverAlign.cancel();
        check("a rejected alignment doesn't cancel others", robot.pathingMgr.isActive());
        robot.pathingMgr.cancel();
    }   //checkDriverAlign

    /**
     * This method moves the stick of the driver for a moment.
     *
     * @param power specifies how far forward, 0.0 to release it.
     */
    private void moveStick(double power)
    {
        robot.robotDriveBase.subsystemControl(TrcDriveSubsystem.AnalogAction.DriveXYTurn, power, 0.0, 0.0);
        step(100, true);
    }   //moveStick

    /**
     * This method moves the clock until the robot is aligned and watches that it doesn't drive into the hub.
     *
     * @param name specifies what is printed.
     * @param target specifies where the robot must be.
     * @return true if it is there and was never too far, false otherwise.
     */
    private boolean waitUntilAligned(String name, TrcPose2d target)
    {
        double maxX = Double.NEGATIVE_INFINITY;
        int startTime = time;

        while (pathingMgr.isActive() && time - startTime < 20000)
        {
            step(1, true);
            TrcPose2d pose = getPose();
            // On its way around the hub the robot is not next to it.
            if (Math.abs(pose.y - BLUE_HUB.y) < 30.0 && pose.x < BLUE_HUB.x) maxX = Math.max(maxX, pose.x);
        }
        int duration = time - startTime;
        step(300, true);
        TrcPose2d pose = getPose();
        double turn = Math.IEEEremainder(pose.angle - target.angle, 360.0);
        PathingMain.out.printf(
            "SimPathing %s: %s after %.2f s, %.2f in and %.2f deg off, %.2f in too far on the way%n", name,
            pathingMgr.getResult(), duration/1000.0, pose.distanceTo(target), turn, maxX - target.x);

        return pathingMgr.getResult() == PathingMgr.Result.COMPLETED && pose.distanceTo(target) < 1.0 &&
               Math.abs(turn) < 1.5 && maxX < target.x + 1.0;
    }   //waitUntilAligned

    /**
     * This method pushes the robot along the field. Its odometry knows about it.
     *
     * @param distance specifies the distance in X direction in inches.
     */
    private void push(double distance)
    {
        TrcPose2d pose = getPose(), odometry = driveBase.getFieldPosition();

        pose.x += distance;
        odometry.x += distance;
        TrcSimulator.getDriveBase().setPose(pose);
        driveBase.setFieldPosition(odometry);
    }   //push

    /**
     * This method stops the robot and puts it at a pose. Its odometry knows about it.
     *
     * @param pose specifies the field pose.
     */
    private void prepare(TrcPose2d pose)
    {
        step(1000, true);
        TrcSimulator.getDriveBase().setPose(pose);
        driveBase.setFieldPosition(pose);
        step(100, true);
    }   //prepare

    /**
     * This method moves the clock until the request is done, and prints how it went.
     *
     * @param name specifies what is printed.
     */
    private void waitUntilDone(String name)
    {
        int startTime = time;

        while (pathingMgr.isActive() && time - startTime < 20000) step(1, true);
        PathingMain.out.printf(
            "SimPathing %s: %s after %.2f s at %s%n", name, pathingMgr.getResult(), (time - startTime)/1000.0,
            getPose());
    }   //waitUntilDone

    /**
     * This method moves the clock and watches the distance to the hubs.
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
            if (pathingMgr.isActive())
            {
                TrcPose2d pose = getPose();
                double dx = Math.min(
                    Math.abs(pose.x - BLUE_HUB.x), Math.abs(pose.x - (RobotParams.Game.fieldLength - BLUE_HUB.x)));
                minHubDistance = Math.min(
                    minHubDistance,
                    Math.hypot(
                        Math.max(dx - HUB_HALF_SIZE, 0.0),
                        Math.max(Math.abs(pose.y - BLUE_HUB.y) - HUB_HALF_SIZE, 0.0)));
            }
        }
    }   //step

    /**
     * This method returns where the simulated robot really is.
     *
     * @return field pose in inches and degrees.
     */
    private static TrcPose2d getPose()
    {
        return TrcSimulator.getDriveBase().getPose();
    }   //getPose

    /**
     * This method checks if the last request got the robot to a pose.
     *
     * @param target specifies the field pose.
     * @return true if it completed and the robot is there, false otherwise.
     */
    private boolean isAt(TrcPose2d target)
    {
        TrcPose2d pose = getPose();

        return pathingMgr.getResult() == PathingMgr.Result.COMPLETED && pose.distanceTo(target) < MAX_END_ERROR &&
               Math.abs(Math.IEEEremainder(pose.angle - target.angle, 360.0)) < 3.0;
    }   //isAt

    /**
     * This method checks if the last request ended without getting anywhere.
     *
     * @param reason specifies the expected reason.
     * @return true if its event is canceled for this reason and nobody owns the drive base because of it.
     */
    private boolean isRejected(PathingMgr.Result reason)
    {
        return event.isCanceled() && pathingMgr.getResult() == reason && !pathingMgr.isActive() &&
               !pathingMgr.toString().equals(driveBase.getCurrentOwner());
    }   //isRejected

    /**
     * This method checks if the robot comes to a stop.
     *
     * @return true if it is stopped, false otherwise.
     */
    private boolean isStopped()
    {
        step(1000, true);
        return !pathingMgr.isActive() && getSpeed() < 0.5;
    }   //isStopped

    /**
     * This method returns how fast the simulated robot really moves.
     *
     * @return speed in inches per second.
     */
    private double getSpeed()
    {
        TrcPose2d pose = getPose();

        step(50, true);
        return pose.distanceTo(getPose())/0.05;
    }   //getSpeed

    /**
     * This method prints the result of a check and ends the program with an error if it failed.
     *
     * @param name specifies what is checked.
     * @param passed specifies true if it is as it must be, false otherwise.
     */
    private void check(String name, boolean passed)
    {
        PathingMain.out.println("SimPathing check: " + name + ": " + (passed? "OK": "FAILED"));
        if (!passed)
        {
            throw new IllegalStateException(
                "Failed: " + name + ", result=" + pathingMgr.getResult() + ", event=" + event + ", pose=" + getPose());
        }
    }   //check

}   //class PathingRunner
