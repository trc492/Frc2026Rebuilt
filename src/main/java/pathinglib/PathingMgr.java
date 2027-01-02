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

package pathinglib;

import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;

import java.util.List;
import java.util.Objects;

import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class drives planned trajectories and routes that are found while the robot is running, and changes from one to
 * the other. Both are driven by the same TrajectoryDrive, so they can never drive at the same time.
 * <p>
 * Every request ends its event: it is signaled if the robot is at the target or the timeout has expired, and canceled
 * in all other cases, also if the request is rejected. Then getResult tells the reason. Call the methods on the main
 * robot thread.
 */
public class PathingMgr extends TrcAutoTask<PathingMgr.State>
{
    /**
     * This enum is how a request ended.
     */
    public enum Result
    {
        COMPLETED,
        TIMED_OUT,
        CANCELED,
        // There is no way to the target, no trajectory, or no planner that answers.
        NO_ROUTE,
        // The target is in an obstacle or outside of the field.
        INVALID_TARGET,
        // Nothing has told the drive base where the robot is on the field.
        POSE_UNKNOWN,
        // The robot is too far away from where it should be.
        OFF_PATH,
        // Another request is still active.
        BUSY,
        // There is no planned trajectory to interrupt.
        NOT_FOLLOWING,
        // Somebody else has the ownership of the drive base.
        NOT_OWNER
    }   //enum Result

    /**
     * This enum is what the active request is doing.
     */
    public enum State
    {
        // Waiting until the robot stands still, because there is no free way to its route at the speed it has.
        SETTLE,
        // Waiting for a route. The robot may still be driving what it drove before.
        SEARCH,
        // Waiting for the way into the route that was found. The robot may still be driving what it drove before.
        JOIN_ROUTE,
        // Waiting for the way back into the interrupted trajectory.
        JOIN_TRAJECTORY,
        // Stopping before a route in another direction.
        STOP,
        // Driving a route to a target.
        DRIVE_ROUTE,
        // Driving slowly and straight to a target that is close to an obstacle.
        APPROACH,
        // Driving a planned trajectory, or the rest of it.
        DRIVE_TRAJECTORY
    }   //enum State

    /**
     * This class contains the parameters. The defaults are good for a start.
     */
    public static class Params
    {
        private double searchTime = 0.1;
        private double stopAcceleration = 200.0;
        private double missedPathCost = 0.01;
        private double maxCorrection = 8.0;
        private double joinAcceleration = 300.0;
        private double joinTurnRadius = 15.0;
        private double joinTurnVelocity = 270.0;
        private double joinTurnAcceleration = 1000.0;
        private double rejoinLookaheadTime = 2.0;
        private double rejoinAcceleration = 100.0;
        private double minTargetChange = 6.0;
        private double minSearchInterval = 0.25;
        private double minTimeLeft = 0.5;
        private double approachVelocity = 30.0;
        private double approachAcceleration = 60.0;
        private double approachPositionTolerance = 0.5;
        private double approachHeadingTolerance = 1.0;

        /**
         * This method sets how long a search is expected to take. A robot that is driving will be this much further
         * when its new route is ready, so the route starts there.
         *
         * @param searchTime specifies the time in seconds.
         * @return this object for chaining.
         */
        public Params setSearchTime(double searchTime)
        {
            this.searchTime = searchTime;
            return this;
        }   //setSearchTime

        /**
         * This method sets how fast the robot stops if its new route goes in another direction.
         *
         * @param acceleration specifies the acceleration in inches per second squared.
         * @return this object for chaining.
         */
        public Params setStopAcceleration(double acceleration)
        {
            this.stopAcceleration = acceleration;
            return this;
        }   //setStopAcceleration

        /**
         * This method sets how much it matters that the robot drives all of its trajectory when it comes back without
         * stopping. It is used if followTrajectory doesn't get another value.
         *
         * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
         *        With 0.0 it comes back as fast as it can. The higher it is, the closer it comes back to where it
         *        left.
         * @return this object for chaining.
         */
        public Params setMissedPathCost(double missedPathCost)
        {
            this.missedPathCost = missedPathCost;
            return this;
        }   //setMissedPathCost

        /**
         * This method sets how far TrajectoryDrive may pull a robot back that was pushed a bit. If it is further away,
         * the robot turns back into its trajectory like after a big push, because pulling makes it turn sharply.
         *
         * @param distance specifies the distance in inches. It must be more than the usual error of TrajectoryDrive.
         * @return this object for chaining.
         */
        public Params setMaxCorrection(double distance)
        {
            this.maxCorrection = distance;
            return this;
        }   //setMaxCorrection

        /**
         * This method sets how hard a moving robot turns into its new route or back to its trajectory. Use what the
         * robot can really do: if it is too high, the robot falls behind and the result is OFF_PATH.
         *
         * @param acceleration specifies the acceleration of the wheels in inches per second squared.
         * @param turnRadius specifies the distance from the center of the robot to a wheel in inches.
         * @param turnVelocity specifies the turn rate in degrees per second.
         * @param turnAcceleration specifies the turn acceleration in degrees per second squared.
         * @return this object for chaining.
         */
        public Params setJoinLimits(
            double acceleration, double turnRadius, double turnVelocity, double turnAcceleration)
        {
            this.joinAcceleration = acceleration;
            this.joinTurnRadius = turnRadius;
            this.joinTurnVelocity = turnVelocity;
            this.joinTurnAcceleration = turnAcceleration;
            return this;
        }   //setJoinLimits

        /**
         * This method sets how the robot comes back to an interrupted trajectory.
         *
         * @param lookaheadTime specifies how much later than the interruption the robot may come back in seconds.
         * @param acceleration specifies how fast it gets back to the planned speed in inches per second squared. It
         *        comes on top of the planned acceleration.
         * @return this object for chaining.
         */
        public Params setRejoin(double lookaheadTime, double acceleration)
        {
            this.rejoinLookaheadTime = lookaheadTime;
            this.rejoinAcceleration = acceleration;
            return this;
        }   //setRejoin

        /**
         * This method sets when updateTarget searches again. A new route for every small change would make the robot
         * drive restlessly.
         *
         * @param minChange specifies how far the target must have moved in inches.
         * @param minInterval specifies the time between two searches in seconds.
         * @param minTimeLeft specifies the time before the end of the route when it doesn't change anymore in seconds.
         * @return this object for chaining.
         */
        public Params setTargetUpdate(double minChange, double minInterval, double minTimeLeft)
        {
            this.minTargetChange = minChange;
            this.minSearchInterval = minInterval;
            this.minTimeLeft = minTimeLeft;
            return this;
        }   //setTargetUpdate

        /**
         * This method sets how alignToPose drives the last part to its target.
         *
         * @param velocity specifies the highest velocity in inches per second.
         * @param acceleration specifies the highest acceleration in inches per second squared.
         * @param positionTolerance specifies how close to the target the robot must get in inches.
         * @param headingTolerance specifies how close to the target heading it must get in degrees.
         * @return this object for chaining.
         */
        public Params setApproach(
            double velocity, double acceleration, double positionTolerance, double headingTolerance)
        {
            this.approachVelocity = velocity;
            this.approachAcceleration = acceleration;
            this.approachPositionTolerance = positionTolerance;
            this.approachHeadingTolerance = headingTolerance;
            return this;
        }   //setApproach

    }   //class Params

    // A planner that works needs much less.
    private static final double MAX_SEARCH_TIME = 2.0;      // in seconds
    // After this the robot is no longer where the way back starts.
    private static final double MAX_JOIN_SEARCH_TIME = 0.1; // in seconds
    // A robot that brakes stands still long before this, unless somebody keeps pushing it.
    private static final double MAX_STOP_TIME = 1.0;        // in seconds
    // A robot that is too far away sooner than this was never on its trajectory, e.g. because it was put at the wrong
    // place. Then driving to the trajectory would surprise everybody.
    private static final double MIN_FOLLOW_TIME = 0.25;     // in seconds
    // How often a robot on a route looks for a way back into its trajectory.
    private static final double EARLY_JOIN_INTERVAL = 0.1;  // in seconds
    // How much later a route comes back if the first place is blocked.
    private static final double BLOCKED_REJOIN_STEP = 0.5;  // in seconds
    // How often a robot that was pushed a bit looks for a better way back.
    private static final double CORRECTION_INTERVAL = 0.1;  // in seconds
    private static final double MAX_CORRECTION_TIME = 0.25; // in seconds
    // A robot that is further off during an approach was pushed, or its position was corrected. TrajectoryDrive would
    // pull it back too fast for a place next to an obstacle.
    private static final double MAX_APPROACH_ERROR = 3.0;   // in inches
    private static final double MAX_APPROACH_TURN = 10.0;   // in degrees
    private static final double APPROACH_INTERVAL = 0.1;    // in seconds
    private static final TrapezoidProfile.Constraints APPROACH_TURN_LIMITS =
        new TrapezoidProfile.Constraints(90.0, 270.0);      // in degrees and seconds
    // A camera measures the target of an approach a bit differently each time. The robot drives to the average of about
    // this time, or it would never settle.
    private static final double TARGET_FILTER_TIME = 0.25;  // in seconds
    private static final double MIN_APPROACH_CHANGE = 0.25; // in inches
    private static final double MIN_APPROACH_TURN = 0.5;    // in degrees
    // Slower than this counts as standing still.
    private static final double MAX_REST_VELOCITY = 5.0;    // in inches per second
    private static final double MAX_REST_TURN_RATE = 15.0;  // in degrees per second

    private final String instanceName;
    private final TrcDriveBase driveBase;
    private final TrajectoryDrive trajectoryDrive;
    private final RoutePlanner routePlanner;
    private final Params params;
    // Null if there is no planner, because then nothing knows the obstacles.
    private final JoinSearch joinSearch;
    private final TrapezoidProfile.Constraints approachLimits;
    private final TrcEvent driveEvent;
    // Going back without the caller (see setAutoRejoin).
    private int maxRejoins = 0;
    private double rejoinExtraTime = 0.0;
    private Runnable offPathCallback = null;
    private int rejoinCount = 0;
    // Data log entries.
    private final TrcDataLog.StringEntry stateEntry;
    private final TrcDataLog.StringEntry resultEntry;
    private final TrcDataLog.Pose2dEntry searchTargetEntry;
    private State loggedState = null;
    private Result result = null;
    private String driveOwner = null;
    private boolean releaseOwnership = false;
    // True while a request replaces another one: the robot keeps driving and keeps its owner.
    private boolean replacing = false;
    private double timedOutTime = 0.0;
    // What the robot is driving, null if nothing.
    private HolonomicTrajectory trajectory = null;
    private List<TrajectoryDrive.Marker> markers = List.of();
    private double requestStartTime = 0.0;
    private double stopStartTime = 0.0;
    private boolean joinedAtRest = false;
    private double driveStartTime = 0.0;
    // The search.
    private TrcPose2d targetPose = null;
    private double searchStartTime = 0.0;
    private double joinStartTime = 0.0;
    // True if the robot is driving to the target already, so it can keep its route if there is no new one.
    private boolean updatingTarget = false;
    // The last part to the target of alignToPose and where it starts, null for the other requests.
    private Approach approach = null;
    private TrcPose2d approachOffset = null;
    // Average of the measured targets.
    private TrcPose2d averageTargetPose = null;
    private double averageTime = 0.0;
    // The trajectory to come back to, null if none.
    private ResumePoint resumePoint = null;
    private double rejoinTime = 0.0;
    // How many seconds the robot may lose to not miss an inch of the trajectory.
    private double missedPathCost;
    // The trajectory that a robot which was pushed a bit turns back into, null if there is no search for that.
    private ResumePoint correctionPoint = null;
    // How long the rest of the trajectory takes after the robot has stopped at rejoinTime.
    private double restDuration = 0.0;
    // The search for a way back while the robot drives its route.
    private boolean earlyJoinSearching = false;
    private boolean earlyJoinFromLeftPoint = true;
    // Where the last planned trajectory was left, null if it was finished.
    private ResumePoint leftPoint = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base.
     * @param trajectoryDrive specifies the object that drives the trajectories.
     * @param routePlanner specifies the object that finds the routes, null if there is none. Then only planned
     *        trajectories can be driven.
     * @param params specifies the parameters.
     */
    public PathingMgr(
        String instanceName, TrcDriveBase driveBase, TrajectoryDrive trajectoryDrive, RoutePlanner routePlanner,
        Params params)
    {
        super(instanceName);
        if (!(params.stopAcceleration > 0.0 && params.joinAcceleration > 0.0 && params.joinTurnRadius > 0.0 &&
              params.joinTurnVelocity > 0.0 && params.joinTurnAcceleration > 0.0 &&
              params.rejoinAcceleration > 0.0 && params.rejoinLookaheadTime > 0.0 &&
              params.approachVelocity > 0.0 && params.approachAcceleration > 0.0 &&
              params.approachPositionTolerance > 0.0 && params.approachHeadingTolerance > 0.0))
        {
            throw new IllegalArgumentException(
                instanceName +
                ": the accelerations, the join and approach limits and the lookahead time must be positive.");
        }

        this.instanceName = instanceName;
        this.driveBase = driveBase;
        this.trajectoryDrive = trajectoryDrive;
        this.routePlanner = routePlanner;
        this.params = params;
        missedPathCost = params.missedPathCost;
        approachLimits = new TrapezoidProfile.Constraints(params.approachVelocity, params.approachAcceleration);
        driveEvent = new TrcEvent(instanceName + ".driveEvent");
        stateEntry = new TrcDataLog.StringEntry(instanceName + "/state");
        resultEntry = new TrcDataLog.StringEntry(instanceName + "/result");
        searchTargetEntry = new TrcDataLog.Pose2dEntry(instanceName + "/searchTarget");
        // A state is active for many loops, tracing all of them would flood the log.
        setStateTracingEnabled(false);
        joinSearch = routePlanner != null?
            new JoinSearch(
                instanceName + ".joinSearch",
                new ResumePoint.JoinLimits(
                    driveBase.getMaxWheelVelocity(), params.joinAcceleration, params.joinTurnRadius,
                    params.joinTurnVelocity, params.joinTurnAcceleration),
                params.rejoinLookaheadTime, routePlanner):
            null;
    }   //PathingMgr

    /**
     * This method lets the robot go back by itself if it is pushed too far away: into its planned trajectory with all
     * the markers that are left, or to its target on a new route. Without it, a push ends the request with OFF_PATH,
     * and the caller can use the resume method. It needs a planner. It doesn't go back if the robot was too far away
     * from the start, or if somebody canceled the drive.
     *
     * @param maxRejoins specifies how often it goes back in one request before the result is OFF_PATH, 0 for never.
     * @param extraTime specifies how much time each of them adds to the timeout of the request in seconds.
     * @param offPathCallback specifies the method to call before it goes back, e.g. to let the cameras correct the
     *        position because the wheels may have slipped. Can be null.
     */
    public void setAutoRejoin(int maxRejoins, double extraTime, Runnable offPathCallback)
    {
        this.maxRejoins = maxRejoins;
        this.rejoinExtraTime = extraTime;
        this.offPathCallback = offPathCallback;
    }   //setAutoRejoin

    /**
     * This method drives a planned trajectory and returns right away. The robot must be at its start.
     *
     * @param owner specifies the owner of the drive base, null to let this object own it during the drive.
     * @param trajectory specifies the trajectory with field poses, in the units of WPILib.
     * @param markers specifies the markers sorted by time, can be null if there are none.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @return true if it was started, false if it was rejected.
     */
    public boolean followTrajectory(
        String owner, HolonomicTrajectory trajectory, List<TrajectoryDrive.Marker> markers, TrcEvent event,
        double timeout)
    {
        return followTrajectory(owner, trajectory, markers, event, timeout, params.missedPathCost);
    }   //followTrajectory

    /**
     * This method drives a planned trajectory that has its own balance of time and path, and returns right away.
     *
     * @param owner specifies the owner of the drive base, null to let this object own it during the drive.
     * @param trajectory specifies the trajectory with field poses, in the units of WPILib.
     * @param markers specifies the markers sorted by time, can be null if there are none.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory after
     *        a push (see Params.setMissedPathCost). The resume method uses it too.
     * @return true if it was started, false if it was rejected.
     */
    public boolean followTrajectory(
        String owner, HolonomicTrajectory trajectory, List<TrajectoryDrive.Marker> markers, TrcEvent event,
        double timeout, double missedPathCost)
    {
        boolean started =
            startRequest(owner, State.DRIVE_TRAJECTORY, trajectory != null? null: Result.NO_ROUTE, event, timeout);

        if (started)
        {
            this.missedPathCost = missedPathCost;
            drive(trajectory, markers != null? markers: List.of());
        }
        return started;
    }   //followTrajectory

    /**
     * This method finds a way to a pose, drives there and stops. It returns right away.
     *
     * @param owner specifies the owner of the drive base, null to let this object own it during the drive.
     * @param targetPose specifies the target field pose in inches and degrees. Null is rejected, e.g. if vision sees
     *        nothing.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @return true if it was started, false if it was rejected.
     */
    public boolean pathfindToPose(String owner, TrcPose2d targetPose, TrcEvent event, double timeout)
    {
        boolean started =
            startRequest(owner, State.SEARCH, targetPose != null? null: Result.INVALID_TARGET, event, timeout);

        if (started)
        {
            // The driver may have been driving until now.
            driveBase.stop(driveOwner);
            startSearch(targetPose);
        }
        return started;
    }   //pathfindToPose

    /**
     * This method drives to a pose that is close to an obstacle, e.g. to score, and returns right away. It finds a way
     * to a place away from the obstacle first, and then drives slowly and straight to the target. A robot that is
     * already in front of the target only does the last part. Nothing checks if the straight part is free.
     *
     * @param owner specifies the owner of the drive base, null to let this object own it during the drive.
     * @param targetPose specifies the target field pose in inches and degrees. Null is rejected, e.g. if vision sees
     *        nothing.
     * @param approachOffset specifies where the straight part starts, seen from the robot at the target. E.g.
     *        (-24, 0, 0) starts 24 inches behind it, so the robot drives forward to the target. The map must be free
     *        there.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @return true if it was started, false if it was rejected.
     */
    public boolean alignToPose(
        String owner, TrcPose2d targetPose, TrcPose2d approachOffset, TrcEvent event, double timeout)
    {
        boolean started = startRequest(
            owner, State.SEARCH, targetPose != null && approachOffset != null? null: Result.INVALID_TARGET, event,
            timeout);

        if (started)
        {
            this.approachOffset = approachOffset.clone();
            approach = new Approach(targetPose, approachOffset, approachLimits, APPROACH_TURN_LIMITS);
            averageTargetPose = targetPose.clone();
            averageTime = TrcTimer.getCurrentTime();
            // The driver may have been driving until now.
            driveBase.stop(driveOwner);
            startApproach();
        }
        return started;
    }   //alignToPose

    /**
     * This method leaves the planned trajectory that is being driven, and drives to a pose. The robot keeps driving
     * the trajectory until the way is found. The event of the trajectory is canceled, and the events of the markers
     * that are left too.
     *
     * @param owner specifies the same owner as for followTrajectory.
     * @param targetPose specifies the target field pose in inches and degrees.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @return where the trajectory was left, for the resume method. Null if it was rejected: no planned trajectory is
     *         being driven, the target is null, or the owner is wrong. Then the robot continues what it is doing.
     */
    public ResumePoint interruptWith(String owner, TrcPose2d targetPose, TrcEvent event, double timeout)
    {
        ResumePoint newResumePoint = null;

        if (!isActive() || sm.getState() != State.DRIVE_TRAJECTORY)
        {
            reject(event, Result.NOT_FOLLOWING);
        }
        else if (targetPose == null)
        {
            reject(event, Result.INVALID_TARGET);
        }
        else if (!Objects.equals(owner != null? owner: instanceName, driveOwner))
        {
            reject(event, Result.NOT_OWNER);
        }
        else
        {
            newResumePoint = getCurrentPoint();
            leftPoint = newResumePoint;
            rejoinCount = 0;
            approach = null;
            requestStartTime = TrcTimer.getCurrentTime();
            replacing = true;
            stopAutoTask(false);
            startAutoTask(driveOwner, State.SEARCH, event);
            replacing = false;
            setTimeout(timeout);
            startSearch(targetPose);
        }

        return newResumePoint;
    }   //interruptWith

    /**
     * This method returns where the last planned trajectory was left, e.g. because the robot was pushed away and the
     * result is OFF_PATH. Give it to the resume method to finish the trajectory.
     *
     * @return where the trajectory was left, null if it was finished or there was none.
     */
    public ResumePoint getResumePoint()
    {
        return leftPoint;
    }   //getResumePoint

    /**
     * This method returns what the robot is driving, e.g. to show it on a dashboard.
     *
     * @return trajectory with field poses, in the units of WPILib. Null if the robot is not driving one.
     */
    public HolonomicTrajectory getTrajectory()
    {
        return trajectory;
    }   //getTrajectory

    /**
     * This method drives back to an interrupted trajectory and finishes it. If it can, the robot turns back into it
     * without stopping, and does all its markers that are left. If there is no free way for that, it searches a route
     * to a bit after the closest place that it has not passed yet, and stops there for a moment. The markers before
     * that place are skipped and their events stay canceled. A callback of a marker is gone after it was called, so
     * set it again.
     *
     * @param owner specifies the owner of the drive base, null to let this object own it during the drive.
     * @param resumePoint specifies what interruptWith or getResumePoint returned. Null is rejected.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout. The rest takes longer than planned.
     * @return true if it was started, false if it was rejected.
     */
    public boolean resume(String owner, ResumePoint resumePoint, TrcEvent event, double timeout)
    {
        boolean started =
            startRequest(owner, State.SEARCH, resumePoint != null? null: Result.NOT_FOLLOWING, event, timeout);

        if (started)
        {
            this.resumePoint = resumePoint;
            driveBase.stop(driveOwner);
            if (joinSearch != null)
            {
                sm.setState(State.JOIN_TRAJECTORY);
                stopStartTime = TrcTimer.getCurrentTime();
                startJoin(resumePoint, missedPathCost);
            }
            else
            {
                startRejoinSearch();
            }
        }
        return started;
    }   //resume

    /**
     * This method changes the target of pathfindToPose, alignToPose or interruptWith while the robot is driving there.
     * It can be called in every loop: it only searches again if the target has moved enough (see
     * Params.setTargetUpdate). The last part of alignToPose also follows small changes.
     *
     * @param newTargetPose specifies the new target field pose in inches and degrees, null if it isn't known now.
     * @return true if it searches a new route, false if the robot keeps the one it has.
     */
    public boolean updateTarget(TrcPose2d newTargetPose)
    {
        return newTargetPose != null && isActive() &&
               (approach != null? updateApproach(newTargetPose): updateRoute(newTargetPose));
    }   //updateTarget

    /**
     * This method changes the target of alignToPose. An invalid target (NaN) is ignored.
     *
     * @param newTargetPose specifies the new target field pose in inches and degrees.
     * @return true if it searches a new route, false otherwise.
     */
    private boolean updateApproach(TrcPose2d newTargetPose)
    {
        TrcPose2d oldTargetPose = approach.getTargetPose();
        boolean approaching = sm.getState() == State.APPROACH;
        double currTime = TrcTimer.getCurrentTime(), elapsedTime = currTime - driveStartTime;
        double distance = newTargetPose.distanceTo(averageTargetPose);
        double turn = Math.IEEEremainder(newTargetPose.angle - averageTargetPose.angle, 360.0);
        boolean searching = false;

        if (Double.isFinite(distance) && Double.isFinite(turn))
        {
            // A target that is somewhere else has moved, that is no noise.
            double weight = distance > MAX_APPROACH_ERROR?
                1.0: Math.min((currTime - averageTime)/TARGET_FILTER_TIME, 1.0);

            averageTargetPose.x += weight*(newTargetPose.x - averageTargetPose.x);
            averageTargetPose.y += weight*(newTargetPose.y - averageTargetPose.y);
            averageTargetPose.angle += weight*turn;
            averageTime = currTime;
        }

        if ((averageTargetPose.distanceTo(oldTargetPose) >= MIN_APPROACH_CHANGE ||
             Math.abs(Math.IEEEremainder(averageTargetPose.angle - oldTargetPose.angle, 360.0)) >=
                MIN_APPROACH_TURN) &&
            (!approaching || elapsedTime >= APPROACH_INTERVAL))
        {
            approach = new Approach(averageTargetPose, approachOffset, approachLimits, APPROACH_TURN_LIMITS);
            if (approaching)
            {
                // Go on from where the robot should be now, so that it doesn't jerk.
                HolonomicSample sample = trajectory.sampleAt(elapsedTime);
                TrcPose2d velocity = new TrcPose2d(
                    UnitConversions.metersToInches(sample.velocity.vx),
                    UnitConversions.metersToInches(sample.velocity.vy), Math.toDegrees(sample.velocity.omega));

                searching = !driveApproach(TrcPose2d.fromPose2d(sample.pose), velocity);
                if (searching) searchApproach();
            }
        }

        // The route only has to get to the start of the approach.
        return searching || updateRoute(approach.getStartPose());
    }   //updateApproach

    /**
     * This method searches a new route if its target has moved enough.
     *
     * @param newTargetPose specifies the new target field pose in inches and degrees.
     * @return true if it searches a new route, false if the robot keeps the one it has.
     */
    private boolean updateRoute(TrcPose2d newTargetPose)
    {
        double currTime = TrcTimer.getCurrentTime();
        boolean update =
            sm.getState() == State.DRIVE_ROUTE && resumePoint == null &&
            newTargetPose.distanceTo(targetPose) >= params.minTargetChange &&
            currTime - searchStartTime >= params.minSearchInterval &&
            trajectory.duration() - (currTime - driveStartTime) >= params.minTimeLeft;

        if (update)
        {
            updatingTarget = true;
            sm.setState(State.SEARCH);
            startSearch(newTargetPose);
        }

        return update;
    }   //updateRoute

    /**
     * This method cancels the active request, if there is one, and stops the robot.
     */
    @Override
    public void cancel()
    {
        if (isActive()) finish(Result.CANCELED);
    }   //cancel

    /**
     * This method returns how the last request ended, also if it was rejected.
     *
     * @return result of the last request, null if it is still active or there was none.
     */
    public Result getResult()
    {
        return result;
    }   //getResult

    /**
     * This method starts the auto task for a request, or rejects the request.
     *
     * @param owner specifies the owner of the drive base, null to let this object own it.
     * @param state specifies the first state.
     * @param problem specifies what is wrong with the request, null if nothing.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @return true if it was started, false if it was rejected.
     */
    private boolean startRequest(String owner, State state, Result problem, TrcEvent event, double timeout)
    {
        boolean started = false;

        if (isActive())
        {
            reject(event, Result.BUSY);
        }
        else if (problem != null)
        {
            reject(event, problem);
        }
        else if (!driveBase.isFieldHeadingKnown())
        {
            reject(event, Result.POSE_UNKNOWN);
        }
        else
        {
            driveOwner = owner != null? owner: instanceName;
            startAutoTask(driveOwner, state, event);
            started = isActive();
            if (started)
            {
                result = null;
                resumePoint = null;
                leftPoint = null;
                approach = null;
                updatingTarget = false;
                rejoinCount = 0;
                requestStartTime = TrcTimer.getCurrentTime();
                setTimeout(timeout);
            }
            else
            {
                reject(event, Result.NOT_OWNER);
            }
        }

        return started;
    }   //startRequest

    /**
     * This method ends the event of a request that can't be started, or its caller would wait forever.
     *
     * @param event specifies the event, can be null if not provided.
     * @param reason specifies why it can't be started.
     */
    private void reject(TrcEvent event, Result reason)
    {
        tracer.traceWarn(instanceName, "Request rejected: " + reason);
        result = reason;
        resultEntry.append(reason.name());
        if (event != null)
        {
            event.clear();
            event.cancel();
        }
    }   //reject

    /**
     * This method sets the time limit of the active request.
     *
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     */
    private void setTimeout(double timeout)
    {
        timedOutTime = timeout > 0.0? TrcTimer.getCurrentTime() + timeout: Double.POSITIVE_INFINITY;
    }   //setTimeout

    /**
     * This method ends the active request and stops the robot.
     *
     * @param reason specifies how it ended.
     */
    private void finish(Result reason)
    {
        tracer.traceInfo(instanceName, "Done: " + reason + ", robotPose=" + driveBase.getFieldPosition());
        // Set both before the event, because somebody may be waiting for the event to read them.
        result = reason;
        resultEntry.append(reason.name());
        stateEntry.append("DONE");
        loggedState = null;
        if (resumePoint != null)
        {
            // It has not come back yet. If it wanted to come back at the end, it is finished.
            if (reason != Result.COMPLETED) leftPoint = resumePoint;
        }
        else if (sm.getState() == State.DRIVE_TRAJECTORY && reason != Result.COMPLETED)
        {
            leftPoint = getCurrentPoint();
        }
        // Whoever waits for a marker that never comes must not wait forever.
        cancelMarkers(markers, List.of());
        if (resumePoint != null) cancelMarkers(resumePoint.markers(), List.of());
        stopAutoTask(reason == Result.COMPLETED || reason == Result.TIMED_OUT);
    }   //finish

    /**
     * This method cancels the events of markers that will not come anymore. It doesn't change the ones that were
     * signaled.
     *
     * @param oldMarkers specifies the markers.
     * @param keptMarkers specifies the markers that will still come. They have the same events, but other times.
     */
    private static void cancelMarkers(
        List<TrajectoryDrive.Marker> oldMarkers, List<TrajectoryDrive.Marker> keptMarkers)
    {
        for (TrajectoryDrive.Marker marker: oldMarkers)
        {
            if (keptMarkers.stream().noneMatch(kept -> kept.event() == marker.event())) marker.event().cancel();
        }
    }   //cancelMarkers

    /**
     * This method returns where the robot is on the trajectory that it is driving.
     *
     * @return point that the resume method can come back to.
     */
    private ResumePoint getCurrentPoint()
    {
        return new ResumePoint(trajectory, markers, TrcTimer.getCurrentTime() - driveStartTime);
    }   //getCurrentPoint

    /**
     * This method starts driving a trajectory. It replaces the one that is being driven.
     *
     * @param newTrajectory specifies the trajectory.
     * @param newMarkers specifies its markers.
     */
    private void drive(HolonomicTrajectory newTrajectory, List<TrajectoryDrive.Marker> newMarkers)
    {
        trajectory = newTrajectory;
        markers = newMarkers;
        correctionPoint = null;
        driveStartTime = TrcTimer.getCurrentTime();
        // No timeout, because the one of the request includes the search.
        boolean approaching = sm.getState() == State.APPROACH;
        trajectoryDrive.start(
            driveOwner, trajectory, markers, driveEvent, 0.0, maxRejoins > 0,
            approaching? params.approachPositionTolerance: trajectoryDrive.getPositionTolerance(),
            approaching? params.approachHeadingTolerance: trajectoryDrive.getHeadingTolerance(),
            approaching? MAX_REST_VELOCITY: Double.POSITIVE_INFINITY);
    }   //drive

    /**
     * This method drives the last part of alignToPose, or searches a route to its start if the robot isn't there.
     */
    private void startApproach()
    {
        if (!driveApproach(driveBase.getFieldPosition(), driveBase.getFieldVelocity())) searchApproach();
    }   //startApproach

    /**
     * This method drives the last part of alignToPose, if the robot can do that from where it is.
     *
     * @param pose specifies the field pose where it starts in inches and degrees.
     * @param velocity specifies the velocity there in field directions, in inches and degrees per second.
     * @return true if it is driving, false if the robot must go to the start of the approach first.
     */
    private boolean driveApproach(TrcPose2d pose, TrcPose2d velocity)
    {
        boolean canStart = approach.canStartFrom(pose, velocity);

        if (canStart)
        {
            sm.setState(State.APPROACH);
            drive(approach.createTrajectory(pose, velocity), List.of());
        }

        return canStart;
    }   //driveApproach

    /**
     * This method stops the robot and searches a route to the start of the approach.
     */
    private void searchApproach()
    {
        // The search must start where the robot is, it may not be where the trajectory is.
        trajectoryDrive.cancel(driveOwner);
        sm.setState(State.SEARCH);
        startSearch(approach.getStartPose());
    }   //searchApproach

    /**
     * This method checks if the robot was pushed during the approach. It goes on slowly from where it is now, or backs
     * out if it can't get to the target from there.
     */
    private void checkApproach()
    {
        double elapsedTime = TrcTimer.getCurrentTime() - driveStartTime;

        if (elapsedTime >= APPROACH_INTERVAL &&
            (trajectoryDrive.getPositionError() > MAX_APPROACH_ERROR ||
             trajectoryDrive.getHeadingError() > MAX_APPROACH_TURN) &&
            !driveApproach(driveBase.getFieldPosition(), driveBase.getFieldVelocity()))
        {
            trajectoryDrive.cancel(driveOwner);
            if (!startAutoRejoin(elapsedTime)) finish(Result.OFF_PATH);
        }
    }   //checkApproach

    /**
     * This method starts the search for a way to a target.
     *
     * @param newTargetPose specifies the target field pose in inches and degrees.
     */
    private void startSearch(TrcPose2d newTargetPose)
    {
        targetPose = newTargetPose.clone();
        searchTargetEntry.append(targetPose);
        searchStartTime = TrcTimer.getCurrentTime();
        if (routePlanner == null)
        {
            finish(Result.NO_ROUTE);
        }
        else if (trajectoryDrive.isActive())
        {
            // The robot will be here when the route is ready.
            HolonomicSample start = trajectory.sampleAt(searchStartTime + params.searchTime - driveStartTime);

            routePlanner.startSearch(
                TrcPose2d.fromPose2d(start.pose),
                new TrcPose2d(
                    UnitConversions.metersToInches(start.velocity.vx),
                    UnitConversions.metersToInches(start.velocity.vy)),
                targetPose);
        }
        else
        {
            routePlanner.startSearch(driveBase.getFieldPosition(), driveBase.getFieldVelocity(), targetPose);
        }
    }   //startSearch

    /**
     * This method starts the search for a route to the best place of the interrupted trajectory that the robot has
     * not passed yet.
     */
    private void startRejoinSearch()
    {
        rejoinTime = resumePoint.findRejoinTime(
            driveBase.getFieldPosition(), driveBase.getMaxWheelVelocity(), params.rejoinLookaheadTime, missedPathCost);
        startSearch(TrcPose2d.fromPose2d(resumePoint.trajectory().sampleAt(rejoinTime).pose));
    }   //startRejoinSearch

    /**
     * This method starts the search for a way from where the robot is to a trajectory, with the velocity that it has.
     *
     * @param point specifies the trajectory and the time in it where the robot may come back.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
     */
    private void startJoin(ResumePoint point, double missedPathCost)
    {
        joinStartTime = TrcTimer.getCurrentTime();
        joinedAtRest = isAtRest();
        joinSearch.start(point, driveBase.getFieldPosition(), driveBase.getFieldVelocity(), missedPathCost);
    }   //startJoin

    /**
     * This method checks if the search for a way into a trajectory is done and drives it. If there is no free way, or
     * if it takes too long, the robot brakes and tries again until it stands still. Then it searches a route instead.
     */
    private void checkJoin()
    {
        boolean done = joinSearch.isDone();

        if (done || TrcTimer.getCurrentTime() - joinStartTime >= MAX_JOIN_SEARCH_TIME)
        {
            ResumePoint joined = done? joinSearch.getResult(): null;

            if (!done) tracer.traceWarn(instanceName, "The way into the trajectory takes too long to calculate.");
            if (sm.getState() == State.JOIN_ROUTE)
            {
                startRoute(joined != null? joined.trajectory(): null);
            }
            else if (joined != null)
            {
                driveJoined(joined);
            }
            else if (!joinedAtRest && TrcTimer.getCurrentTime() - stopStartTime < MAX_STOP_TIME)
            {
                // The wheels are braking already. The slower the robot is, the more ways are free.
                startJoin(resumePoint, missedPathCost);
            }
            else
            {
                sm.setState(State.SEARCH);
                startRejoinSearch();
            }
        }
    }   //checkJoin

    /**
     * This method drives a way back into the interrupted trajectory and its rest.
     *
     * @param joined specifies the trajectory with both.
     */
    private void driveJoined(ResumePoint joined)
    {
        cancelMarkers(resumePoint.markers(), joined.markers());
        resumePoint = null;
        sm.setState(State.DRIVE_TRAJECTORY);
        drive(joined.trajectory(), joined.markers());
    }   //driveJoined

    /**
     * This method lets a robot that drives a route back to its trajectory leave the route as soon as there is a free
     * way into the trajectory, so that it doesn't have to stop at the end of the route. It takes turns with two
     * places: where the trajectory was left, which misses the least, and where the route ends.
     */
    private void checkEarlyJoin()
    {
        double searchTime = TrcTimer.getCurrentTime() - joinStartTime;

        if (earlyJoinSearching && joinSearch.isDone())
        {
            ResumePoint joined = joinSearch.getResult();
            double timeLeft = trajectory.duration() - (TrcTimer.getCurrentTime() - driveStartTime) + restDuration;

            earlyJoinSearching = false;
            // A robot that has gone far already would lose time if it turned back to where it left.
            if (joined != null && searchTime < MAX_JOIN_SEARCH_TIME && joined.trajectory().duration() < timeLeft)
            {
                tracer.traceInfo(
                    instanceName,
                    "Leaving the route early: duration=" + joined.trajectory().duration() + ", timeLeft=" + timeLeft +
                    ", fromLeftPoint=" + earlyJoinFromLeftPoint);
                driveJoined(joined);
            }
            else
            {
                earlyJoinFromLeftPoint = !earlyJoinFromLeftPoint;
            }
        }
        else if (!earlyJoinSearching && searchTime >= EARLY_JOIN_INTERVAL)
        {
            earlyJoinSearching = true;
            ResumePoint point = earlyJoinFromLeftPoint?
                resumePoint: new ResumePoint(resumePoint.trajectory(), resumePoint.markers(), rejoinTime);
            startJoin(point, missedPathCost);
        }
    }   //checkEarlyJoin

    /**
     * This method checks if the robot stands still.
     *
     * @return true if it does, false if it moves.
     */
    private boolean isAtRest()
    {
        TrcPose2d velocity = driveBase.getFieldVelocity();

        return Math.hypot(velocity.x, velocity.y) <= MAX_REST_VELOCITY &&
               Math.abs(velocity.angle) <= MAX_REST_TURN_RATE;
    }   //isAtRest

    /**
     * This method searches again as soon as the robot stands still.
     */
    private void checkSettled()
    {
        if (isAtRest())
        {
            sm.setState(State.SEARCH);
            startSearch(targetPose);
        }
        else if (TrcTimer.getCurrentTime() - searchStartTime >= MAX_SEARCH_TIME)
        {
            // Somebody keeps pushing it.
            finish(Result.NO_ROUTE);
        }
    }   //checkSettled

    /**
     * This method drives a route. If there is none that starts with the velocity of the robot, the robot stops and
     * searches again.
     *
     * @param route specifies the route, null if there is no free way into it.
     */
    private void startRoute(HolonomicTrajectory route)
    {
        if (route != null)
        {
            sm.setState(State.DRIVE_ROUTE);
            drive(route, List.of());
            if (resumePoint != null)
            {
                earlyJoinSearching = false;
                earlyJoinFromLeftPoint = true;
                restDuration = rejoinTime < resumePoint.trajectory().duration()?
                    resumePoint.createRest(rejoinTime, params.rejoinAcceleration).duration(): 0.0;
            }
        }
        else if (trajectoryDrive.isActive())
        {
            sm.setState(State.STOP);
            drive(getCurrentPoint().createStop(params.stopAcceleration), List.of());
        }
        else
        {
            sm.setState(State.SETTLE);
        }
    }   //startRoute

    /**
     * This method checks if the search is done and drives the route.
     */
    private void checkSearch()
    {
        RoutePlanner.Status status = routePlanner.getStatus();

        if (status == RoutePlanner.Status.FOUND)
        {
            updatingTarget = false;
            if (isAtRest())
            {
                startRoute(routePlanner.getRoute());
            }
            else
            {
                // A moving robot turns into the route without stopping.
                sm.setState(State.JOIN_ROUTE);
                startJoin(new ResumePoint(routePlanner.getRoute(), List.of(), 0.0), 0.0);
            }
        }
        else if (
            status != RoutePlanner.Status.SEARCHING ||
            TrcTimer.getCurrentTime() - searchStartTime >= MAX_SEARCH_TIME)
        {
            if (updatingTarget)
            {
                tracer.traceWarn(instanceName, "Keeping the old route, no way to " + targetPose + ": " + status);
                updatingTarget = false;
                sm.setState(State.DRIVE_ROUTE);
            }
            else if (
                status != RoutePlanner.Status.SEARCHING && resumePoint != null &&
                rejoinTime < resumePoint.trajectory().duration())
            {
                // Something is in the way at this place of the trajectory, so try a later one.
                rejoinTime = Math.min(
                    rejoinTime + BLOCKED_REJOIN_STEP, resumePoint.trajectory().duration());
                startSearch(TrcPose2d.fromPose2d(resumePoint.trajectory().sampleAt(rejoinTime).pose));
            }
            else
            {
                finish(status == RoutePlanner.Status.INVALID_TARGET? Result.INVALID_TARGET: Result.NO_ROUTE);
            }
        }
    }   //checkSearch

    /**
     * This method lets the robot go back by itself after it was pushed too far away (see setAutoRejoin).
     *
     * @param offPathTime specifies when it was too far away in seconds since the start of its trajectory, negative if
     *        it wasn't.
     * @return true if it goes back, false if it must not.
     */
    private boolean startAutoRejoin(double offPathTime)
    {
        boolean following = sm.getState() == State.DRIVE_TRAJECTORY;
        TrcPose2d robotPose = driveBase.getFieldPosition();
        boolean goBack =
            rejoinCount < maxRejoins && joinSearch != null && offPathTime >= 0.0 &&
            (!following || TrcTimer.getCurrentTime() - requestStartTime >= MIN_FOLLOW_TIME) &&
            Double.isFinite(robotPose.x) && Double.isFinite(robotPose.y) && Double.isFinite(robotPose.angle);

        if (goBack)
        {
            rejoinCount++;
            timedOutTime += rejoinExtraTime;
            tracer.traceWarn(
                instanceName, "Pushed away, going back " + rejoinCount + "/" + maxRejoins + ": robotPose=" + robotPose);
            if (offPathCallback != null) offPathCallback.run();
            if (following) resumePoint = new ResumePoint(trajectory, markers, offPathTime);
            if (resumePoint != null)
            {
                sm.setState(State.JOIN_TRAJECTORY);
                stopStartTime = TrcTimer.getCurrentTime();
                startJoin(resumePoint, missedPathCost);
            }
            else
            {
                sm.setState(State.SEARCH);
                startSearch(targetPose);
            }
        }

        return goBack;
    }   //startAutoRejoin

    /**
     * This method checks if the robot is done driving.
     */
    private void checkDrive()
    {
        if (!driveBase.hasOwnership(driveOwner))
        {
            // Somebody took the ownership away, so nothing drives the robot anymore.
            finish(Result.NOT_OWNER);
        }
        else if (driveEvent.isCanceled())
        {
            if (!startAutoRejoin(trajectoryDrive.getOffPathTime())) finish(Result.OFF_PATH);
        }
        else if (driveEvent.isSignaled())
        {
            if (sm.getState() == State.STOP)
            {
                sm.setState(State.SEARCH);
                startSearch(targetPose);
            }
            else if (resumePoint != null && rejoinTime < resumePoint.trajectory().duration())
            {
                HolonomicTrajectory rest = resumePoint.createRest(rejoinTime, params.rejoinAcceleration);
                List<TrajectoryDrive.Marker> restMarkers =
                    resumePoint.createRestMarkers(rejoinTime, params.rejoinAcceleration);

                tracer.traceInfo(
                    instanceName,
                    "Back on the trajectory: interrupted=" + resumePoint.time() + ", rejoined=" + rejoinTime +
                    ", markersLeft=" + restMarkers.size());
                cancelMarkers(resumePoint.markers(), restMarkers);
                resumePoint = null;
                sm.setState(State.DRIVE_TRAJECTORY);
                drive(rest, restMarkers);
            }
            else if (sm.getState() == State.DRIVE_ROUTE && approach != null)
            {
                startApproach();
            }
            else
            {
                finish(Result.COMPLETED);
            }
        }
        else if (sm.getState() == State.DRIVE_ROUTE && resumePoint != null)
        {
            checkEarlyJoin();
        }
        else if (sm.getState() == State.APPROACH)
        {
            checkApproach();
        }
        else if (sm.getState() == State.DRIVE_TRAJECTORY && joinSearch != null && maxRejoins > 0)
        {
            checkCorrection();
        }
    }   //checkDrive

    /**
     * This method lets a robot that was pushed a bit turn back into its trajectory at speed. TrajectoryDrive would pull
     * it straight back to where it should be now, with sharp turns. Until the way is calculated, and if there is none,
     * TrajectoryDrive does that.
     */
    private void checkCorrection()
    {
        double searchTime = TrcTimer.getCurrentTime() - joinStartTime;

        if (correctionPoint != null && joinSearch.isDone())
        {
            ResumePoint joined = joinSearch.getResult();

            correctionPoint = null;
            double timeLeft = trajectory.duration() - (TrcTimer.getCurrentTime() - driveStartTime);

            // Near the end TrajectoryDrive is faster.
            if (joined != null && searchTime < MAX_JOIN_SEARCH_TIME &&
                joined.trajectory().duration() <= timeLeft + MAX_CORRECTION_TIME)
            {
                List<TrajectoryDrive.Marker> markersLeft = trajectoryDrive.takeMarkersLeft();

                drive(
                    joined.trajectory(),
                    joined.markers().stream().filter(
                        marker -> markersLeft.stream().anyMatch(left -> left.event() == marker.event())).toList());
            }
        }
        else if (correctionPoint == null && searchTime >= CORRECTION_INTERVAL &&
                 trajectoryDrive.getPositionError() > params.maxCorrection)
        {
            correctionPoint = getCurrentPoint();
            startJoin(correctionPoint, missedPathCost);
        }
    }   //checkCorrection

    //
    // Implements TrcAutoTask abstract methods.
    //

    /**
     * This method is called to acquire the ownership of the drive base. It remembers if the caller had it already,
     * because then the caller keeps it.
     *
     * @param owner specifies the owner to acquire the ownership.
     * @return true if the owner has the ownership, false otherwise.
     */
    @Override
    protected boolean acquireSubsystemsOwnership(String owner)
    {
        boolean hadOwnership = driveBase.hasOwnership(owner);
        boolean success = driveBase.acquireExclusiveAccess(owner);

        if (!replacing) releaseOwnership = success && !hadOwnership;
        return success;
    }   //acquireSubsystemsOwnership

    /**
     * This method is called to release the ownership of the drive base.
     *
     * @param owner specifies the owner that acquired the ownership.
     */
    @Override
    protected void releaseSubsystemsOwnership(String owner)
    {
        if (!replacing && releaseOwnership)
        {
            driveBase.releaseExclusiveAccess(owner);
            releaseOwnership = false;
        }
    }   //releaseSubsystemsOwnership

    /**
     * This method is called to stop the drive base.
     *
     * @param owner specifies the owner that acquired the ownership.
     */
    @Override
    protected void stopSubsystems(String owner)
    {
        if (!replacing)
        {
            trajectoryDrive.cancel(owner);
            driveBase.stop(owner);
            trajectory = null;
            markers = List.of();
        }
    }   //stopSubsystems

    /**
     * This method is called in every loop of the main robot thread while a request is active.
     *
     * @param owner specifies the owner of the drive base.
     * @param state specifies the current state.
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the current robot mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    protected void runTaskState(
        String owner, State state, TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        if (state != loggedState)
        {
            stateEntry.append(state.name());
            loggedState = state;
        }

        if (TrcTimer.getCurrentTime() >= timedOutTime)
        {
            finish(Result.TIMED_OUT);
        }
        else if (state == State.SETTLE)
        {
            checkSettled();
        }
        else if (state == State.SEARCH)
        {
            checkSearch();
        }
        else if (state == State.JOIN_ROUTE || state == State.JOIN_TRAJECTORY)
        {
            checkJoin();
        }
        else
        {
            checkDrive();
        }
    }   //runTaskState

}   //class PathingMgr
