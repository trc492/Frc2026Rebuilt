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

import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.util.UnitConversions;

import java.util.List;

import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class drives a holonomic drive base along a trajectory on its time schedule. In every loop it looks up where
 * the robot should be now, and drives with the planned velocity plus a correction for the position error. The drive
 * base must have velocity control enabled.
 * <p>
 * The schedule doesn't wait for a robot that falls behind, so the trajectory must be one that the robot can drive. If
 * the robot gets too far away from it, the drive is canceled.
 */
public class TrajectoryDrive
{
    // Choreo leaves tiny velocities at the end of a trajectory that stops, in inches or degrees per second.
    private static final double MIN_VELOCITY = 0.5;

    /**
     * This class is a time in a trajectory at which something else must happen, e.g. starting the intake. The time is
     * the one of the plan: it comes even if the robot is a bit behind.
     *
     * @param name specifies the name, it doesn't have to be unique.
     * @param time specifies the time since the start of the trajectory in seconds.
     * @param event specifies the event that is signaled at that time. It is canceled if the drive ends before.
     */
    public record Marker(String name, double time, TrcEvent event)
    {
    }   //record Marker

    /**
     * This class contains the parameters of the drive. The gains and the max turn velocity must be set.
     */
    public static class Params
    {
        private double positionKp = 0.0;
        private double headingKp = 0.0;
        private double accelerationTime = 0.0;
        private double maxTurnVelocity = 0.0;
        private double positionTolerance = 1.0;
        private double headingTolerance = 2.0;
        private double maxPositionError = 24.0;
        private double maxHeadingError = 60.0;

        /**
         * This method sets how strongly an error is corrected.
         *
         * @param positionKp specifies the velocity in inches per second for each inch of position error.
         * @param headingKp specifies the turn rate in degrees per second for each degree of heading error.
         * @return this object for chaining.
         */
        public Params setGains(double positionKp, double headingKp)
        {
            this.positionKp = positionKp;
            this.headingKp = headingKp;
            return this;
        }   //setGains

        /**
         * This method sets how far ahead of the planned velocity the robot is told to drive while it speeds up or
         * slows down, because the wheels need time to follow. It is not used for turning.
         *
         * @param accelerationTime specifies the time in seconds that the wheels are behind, 0.0 to not correct for it.
         * @return this object for chaining.
         */
        public Params setAccelerationTime(double accelerationTime)
        {
            this.accelerationTime = accelerationTime;
            return this;
        }   //setAccelerationTime

        /**
         * This method sets the turn rate of the drive base at full turn power.
         *
         * @param maxTurnVelocity specifies the same value as the drive base has, in degrees per second.
         * @return this object for chaining.
         */
        public Params setMaxTurnVelocity(double maxTurnVelocity)
        {
            this.maxTurnVelocity = maxTurnVelocity;
            return this;
        }   //setMaxTurnVelocity

        /**
         * This method sets how close to the end of the trajectory the robot must get.
         *
         * @param positionTolerance specifies the position tolerance in inches.
         * @param headingTolerance specifies the heading tolerance in degrees.
         * @return this object for chaining.
         */
        public Params setTolerances(double positionTolerance, double headingTolerance)
        {
            this.positionTolerance = positionTolerance;
            this.headingTolerance = headingTolerance;
            return this;
        }   //setTolerances

        /**
         * This method sets the errors at which the drive gives up. It keeps the robot from racing across the field when
         * it isn't at the start of the trajectory, and from spinning when the gyro stops working.
         *
         * @param maxPositionError specifies the distance from where the robot should be in inches.
         * @param maxHeadingError specifies the difference from the planned heading in degrees, less than 180.
         * @return this object for chaining.
         */
        public Params setMaxErrors(double maxPositionError, double maxHeadingError)
        {
            this.maxPositionError = maxPositionError;
            this.maxHeadingError = maxHeadingError;
            return this;
        }   //setMaxErrors

    }   //class Params

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final String instanceName;
    private final TrcDriveBase driveBase;
    private final Params params;
    private final TrcTaskMgr.TaskObject driveTaskObj;
    private final Setpoint setpoint = new Setpoint();
    private final ChassisVelocities velocity = new ChassisVelocities();
    // Data log entries. AdvantageScope shows the target pose as a ghost robot next to the robot pose.
    private final TrcDataLog.Pose2dEntry targetPoseEntry;
    private final TrcDataLog.DoubleEntry positionErrorEntry;
    private final TrcDataLog.DoubleEntry headingErrorEntry;
    private final TrcPose2d targetPose = new TrcPose2d();
    private HolonomicTrajectory trajectory = null;
    private List<Marker> markers = List.of();
    private int nextMarker = 0;
    private String owner = null;
    private TrcEvent completionEvent = null;
    private double startTime = 0.0;
    private double timedOutTime = 0.0;
    private boolean keepMarkers = false;
    private double positionTolerance = 0.0;
    private double headingTolerance = 0.0;
    private double maxEndVelocity = 0.0;
    // When the robot got too far away in the last drive, in seconds since its start. Negative if it didn't.
    private double offPathTime = -1.0;
    private double positionError = 0.0;
    private double headingError = 0.0;
    // The largest errors of the last drive.
    private double largestPositionError = 0.0;
    private double largestHeadingError = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base, it must be holonomic and have its max wheel velocity set.
     * @param params specifies the parameters of the drive.
     */
    public TrajectoryDrive(String instanceName, TrcDriveBase driveBase, Params params)
    {
        if (!driveBase.supportsHolonomicDrive() || !driveBase.isDriveVelocityControlEnabled())
        {
            throw new IllegalArgumentException(
                instanceName + ": the drive base must be holonomic and have velocity control.");
        }

        if (!(params.positionKp > 0.0 && params.headingKp > 0.0 && params.maxTurnVelocity > 0.0))
        {
            throw new IllegalArgumentException(instanceName + ": the gains and max turn velocity must be positive.");
        }

        this.instanceName = instanceName;
        targetPoseEntry = new TrcDataLog.Pose2dEntry(instanceName + "/targetPose");
        positionErrorEntry = new TrcDataLog.DoubleEntry(instanceName + "/positionError", "in");
        headingErrorEntry = new TrcDataLog.DoubleEntry(instanceName + "/headingError", "deg");
        this.driveBase = driveBase;
        this.params = params;
        driveTaskObj = TrcTaskMgr.createTask(instanceName + ".driveTask", this::driveTask);
    }   //TrajectoryDrive

    /**
     * This method starts driving a trajectory and returns right away. The robot must be at its start. It replaces the
     * trajectory that is being driven, if there is one.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the drive base, can be null.
     * @param trajectory specifies the trajectory with field poses, in the units of WPILib.
     * @param markers specifies the markers sorted by time, can be null if there are none.
     * @param event specifies the event to signal when the robot is at the end or the timeout has expired, can be null
     *        if not provided. It is canceled if the drive is canceled, the robot gets too far away, or the owner is
     *        wrong. The events of the markers are canceled too.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout. The robot may need longer than the
     *        trajectory to get to the end.
     */
    public void start(
        String owner, HolonomicTrajectory trajectory, List<Marker> markers, TrcEvent event, double timeout)
    {
        start(
            owner, trajectory, markers, event, timeout, false, params.positionTolerance, params.headingTolerance,
            Double.POSITIVE_INFINITY);
    }   //start

    /**
     * This method starts driving a trajectory for a caller that drives back to it if the robot gets too far away.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the drive base, can be null.
     * @param trajectory specifies the trajectory with field poses, in the units of WPILib.
     * @param markers specifies the markers sorted by time, can be null if there are none.
     * @param event specifies the event to signal when done, can be null if not provided.
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @param keepMarkers specifies true to leave the events of the markers that are left alone if the robot gets too
     *        far away. Then the caller must signal or cancel them.
     * @param positionTolerance specifies how close to the end the robot must get in inches.
     * @param headingTolerance specifies how close to the heading at the end it must get in degrees.
     * @param maxEndVelocity specifies how fast the robot may still be there in inches per second. Otherwise it could
     *        be done while it slides past the end.
     */
    synchronized void start(
        String owner, HolonomicTrajectory trajectory, List<Marker> markers, TrcEvent event, double timeout,
        boolean keepMarkers, double positionTolerance, double headingTolerance, double maxEndVelocity)
    {
        if (driveBase.validateOwnership(owner))
        {
            if (isActive()) stop(false);
            this.owner = owner;
            this.trajectory = trajectory;
            this.markers = markers != null? markers: List.of();
            for (Marker marker: this.markers) marker.event().clear();
            nextMarker = 0;
            setpoint.reset();
            completionEvent = event;
            if (event != null) event.clear();
            this.keepMarkers = keepMarkers;
            this.maxEndVelocity = maxEndVelocity;
            this.positionTolerance = positionTolerance;
            this.headingTolerance = headingTolerance;
            offPathTime = -1.0;
            positionError = 0.0;
            headingError = 0.0;
            largestPositionError = 0.0;
            largestHeadingError = 0.0;
            startTime = TrcTimer.getCurrentTime();
            timedOutTime = timeout > 0.0? startTime + timeout: Double.POSITIVE_INFINITY;
            driveTaskObj.registerTask(TrcTaskMgr.TaskType.OUTPUT_TASK);
        }
        else
        {
            // Whoever waits for a drive that never starts must not wait forever.
            tracer.traceWarn(instanceName, "Not started, " + owner + " doesn't own the drive base.");
            if (markers != null)
            {
                for (Marker marker: markers) cancelEvent(marker.event());
            }
            if (event != null) cancelEvent(event);
        }
    }   //start

    /**
     * This method returns when the robot got too far away in the last drive. It tells that apart from a drive that
     * somebody canceled.
     *
     * @return time since the start of the trajectory in seconds, negative if the drive didn't end like that.
     */
    synchronized double getOffPathTime()
    {
        return offPathTime;
    }   //getOffPathTime

    /**
     * This method returns how strongly a position error is corrected.
     *
     * @return velocity in inches per second for each inch of error.
     */
    synchronized double getPositionKp()
    {
        return params.positionKp;
    }   //getPositionKp

    /**
     * This method returns how strongly a heading error is corrected.
     *
     * @return turn rate in degrees per second for each degree of error.
     */
    synchronized double getHeadingKp()
    {
        return params.headingKp;
    }   //getHeadingKp

    /**
     * This method returns how far ahead of the planned velocity the robot is told to drive.
     *
     * @return time in seconds.
     */
    synchronized double getAccelerationTime()
    {
        return params.accelerationTime;
    }   //getAccelerationTime

    /**
     * This method returns the position tolerance of a normal drive.
     *
     * @return position tolerance in inches.
     */
    synchronized double getPositionTolerance()
    {
        return params.positionTolerance;
    }   //getPositionTolerance

    /**
     * This method returns the heading tolerance of a normal drive.
     *
     * @return heading tolerance in degrees.
     */
    synchronized double getHeadingTolerance()
    {
        return params.headingTolerance;
    }   //getHeadingTolerance

    /**
     * This method changes how the position is corrected until the robot program restarts, for tuning.
     *
     * @param positionKp specifies the velocity in inches per second for each inch of position error.
     * @param accelerationTime specifies the time in seconds that the wheels are behind.
     * @param positionTolerance specifies the position tolerance in inches.
     * @return true if the values are used, false if one of them is invalid and nothing changed.
     */
    synchronized boolean tunePosition(double positionKp, double accelerationTime, double positionTolerance)
    {
        boolean valid =
            Double.isFinite(positionKp) && positionKp > 0.0 && Double.isFinite(accelerationTime) &&
            accelerationTime >= 0.0 && Double.isFinite(positionTolerance) && positionTolerance > 0.0;

        if (valid)
        {
            params.positionKp = positionKp;
            params.accelerationTime = accelerationTime;
            params.positionTolerance = positionTolerance;
        }

        return valid;
    }   //tunePosition

    /**
     * This method changes how the heading is corrected until the robot program restarts, for tuning.
     *
     * @param headingKp specifies the turn rate in degrees per second for each degree of heading error.
     * @param headingTolerance specifies the heading tolerance in degrees.
     * @return true if the values are used, false if one of them is invalid and nothing changed.
     */
    synchronized boolean tuneHeading(double headingKp, double headingTolerance)
    {
        boolean valid =
            Double.isFinite(headingKp) && headingKp > 0.0 && Double.isFinite(headingTolerance) &&
            headingTolerance > 0.0;

        if (valid)
        {
            params.headingKp = headingKp;
            params.headingTolerance = headingTolerance;
        }

        return valid;
    }   //tuneHeading

    /**
     * This method returns where the robot should be now, or where it should have been at the end of the last drive.
     *
     * @return field pose in inches and degrees.
     */
    synchronized TrcPose2d getTargetPose()
    {
        return targetPose.clone();
    }   //getTargetPose

    /**
     * This method returns how far the heading of the robot is from where it should be now.
     *
     * @return difference in degrees, never negative.
     */
    synchronized double getHeadingError()
    {
        return headingError;
    }   //getHeadingError

    /**
     * This method returns how far the robot was from where it should be at most in the last drive.
     *
     * @return distance in inches.
     */
    synchronized double getLargestPositionError()
    {
        return largestPositionError;
    }   //getLargestPositionError

    /**
     * This method returns how far the heading was from where it should be at most in the last drive.
     *
     * @return difference in degrees.
     */
    synchronized double getLargestHeadingError()
    {
        return largestHeadingError;
    }   //getLargestHeadingError

    /**
     * This method returns how far the robot is from where it should be now.
     *
     * @return distance in inches.
     */
    synchronized double getPositionError()
    {
        return positionError;
    }   //getPositionError

    /**
     * This method takes the markers away that are left, so that another trajectory can signal them. The one that is
     * being driven doesn't signal or cancel them anymore.
     *
     * @return markers that were not signaled.
     */
    synchronized List<Marker> takeMarkersLeft()
    {
        List<Marker> markersLeft = markers.subList(nextMarker, markers.size());

        nextMarker = markers.size();
        return markersLeft;
    }   //takeMarkersLeft

    /**
     * This method cancels an event, also if it still has the result of its last use.
     *
     * @param event specifies the event.
     */
    private static void cancelEvent(TrcEvent event)
    {
        event.clear();
        event.cancel();
    }   //cancelEvent

    /**
     * This method checks if a trajectory is being driven.
     *
     * @return true if it is, false otherwise.
     */
    public synchronized boolean isActive()
    {
        return driveTaskObj.isRegistered();
    }   //isActive

    /**
     * This method stops the robot and cancels the event. Call it when all drive operations are canceled, e.g. in
     * cancelDriveBase of the robot class.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the drive base, can be null.
     */
    public synchronized void cancel(String owner)
    {
        if (isActive() && driveBase.validateOwnership(owner))
        {
            stop(false);
        }
    }   //cancel

    /**
     * This method stops the robot and tells the caller of start. The caller must hold the lock.
     *
     * @param completed specifies true to signal the event, false to cancel it.
     */
    private void stop(boolean completed)
    {
        TrcEvent event = completionEvent;

        driveTaskObj.unregisterTask();
        driveBase.stop(owner);
        owner = null;
        trajectory = null;
        completionEvent = null;
        // Whoever waits for a marker that never comes must not wait forever.
        while (nextMarker < markers.size()) markers.get(nextMarker++).event().cancel();
        if (event != null)
        {
            if (completed) event.signal(); else event.cancel();
        }
    }   //stop

    /**
     * This method runs on the IO thread right after the odometry is updated.
     *
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the current robot mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    private synchronized void driveTask(
        TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        // It may have been canceled by another thread just before this call.
        if (isActive())
        {
            double currTime = TrcTimer.getCurrentTime();
            double elapsedTime = currTime - startTime;
            TrcPose2d robotPose = driveBase.getFieldPosition();
            setpoint.update(trajectory.getSamples(), elapsedTime);
            positionError = setpoint.getPositionError(robotPose);
            headingError = Math.abs(setpoint.getHeadingError(robotPose));
            largestPositionError = Math.max(largestPositionError, positionError);
            largestHeadingError = Math.max(largestHeadingError, headingError);
            boolean timedOut = currTime >= timedOutTime;
            // A trajectory that ends while moving has nowhere to settle, driving on would leave its end.
            boolean done =
                elapsedTime >= trajectory.duration() &&
                (setpoint.isMoving() ||
                 positionError <= positionTolerance && headingError <= headingTolerance &&
                 isSlowerThan(maxEndVelocity));

            targetPose.x = setpoint.x;
            targetPose.y = setpoint.y;
            targetPose.angle = setpoint.heading;
            targetPoseEntry.append(targetPose);
            positionErrorEntry.append(positionError);
            headingErrorEntry.append(headingError);
            signalMarkers(done? Double.POSITIVE_INFINITY: elapsedTime);

            if (done || timedOut)
            {
                tracer.traceInfo(
                    instanceName,
                    "Done: elapsed=" + elapsedTime + ", timedOut=" + timedOut + ", posError=" + positionError +
                    ", robotPose=" + robotPose);
                stop(true);
            }
            // Written so that an invalid pose (NaN) also cancels.
            else if (!(positionError <= params.maxPositionError && headingError <= params.maxHeadingError))
            {
                tracer.traceWarn(
                    instanceName,
                    "Canceled, too far off the trajectory: elapsed=" + elapsedTime + ", posError=" + positionError +
                    ", headingError=" + headingError + ", robotPose=" + robotPose);
                offPathTime = elapsedTime;
                if (keepMarkers) nextMarker = markers.size();
                stop(false);
            }
            else
            {
                setpoint.calculate(robotPose, params, velocity);
                double maxWheelVelocity = driveBase.getMaxWheelVelocity();

                driveBase.holonomicDrive(
                    owner, velocity.vx/maxWheelVelocity, velocity.vy/maxWheelVelocity,
                    velocity.omega/params.maxTurnVelocity, robotPose.angle);
            }
        }
    }   //driveTask

    /**
     * This method checks how fast the robot is.
     *
     * @param maxVelocity specifies the velocity in inches per second.
     * @return true if the robot is not faster, false if it is.
     */
    private boolean isSlowerThan(double maxVelocity)
    {
        TrcPose2d robotVelocity = driveBase.getFieldVelocity();

        return Math.hypot(robotVelocity.x, robotVelocity.y) <= maxVelocity;
    }   //isSlowerThan

    /**
     * This method signals the events of the markers whose time has come. The caller must hold the lock.
     *
     * @param elapsedTime specifies the time since the start of the trajectory in seconds.
     */
    private void signalMarkers(double elapsedTime)
    {
        while (nextMarker < markers.size() && markers.get(nextMarker).time() <= elapsedTime)
        {
            Marker marker = markers.get(nextMarker++);

            tracer.traceInfo(instanceName, "Marker " + marker.name() + ": elapsed=" + elapsedTime);
            marker.event().signal();
        }
    }   //signalMarkers

    /**
     * This class is where the robot should be at one time, in inches and degrees. One object is reused for all loops,
     * because Trajectory.sampleAt creates several objects each time.
     */
    static class Setpoint
    {
        private int index = 0;
        double x, y, heading;
        double xVel, yVel, turnRate;
        double xAccel, yAccel;

        /**
         * This method goes back to the start of a trajectory.
         */
        void reset()
        {
            index = 0;
        }   //reset

        /**
         * This method looks up a time that is not before the one of the last call.
         *
         * @param samples specifies the samples of the trajectory.
         * @param time specifies the time since the start of the trajectory in seconds.
         */
        void update(List<HolonomicSample> samples, double time)
        {
            while (index + 1 < samples.size() && samples.get(index + 1).time <= time) index++;

            HolonomicSample sample = samples.get(index);
            ChassisVelocities vel = sample.velocity;
            ChassisAccelerations accel = sample.acceleration;
            // The acceleration is constant up to the next sample. The robot stays at the last one.
            boolean atEnd = index + 1 == samples.size();
            double dt = atEnd? 0.0: time - sample.time;

            x = UnitConversions.metersToInches(sample.pose.getX() + (vel.vx + 0.5*accel.ax*dt)*dt);
            y = UnitConversions.metersToInches(sample.pose.getY() + (vel.vy + 0.5*accel.ay*dt)*dt);
            heading = Math.toDegrees(
                sample.pose.getRotation().getRadians() + (vel.omega + 0.5*accel.alpha*dt)*dt);
            xVel = UnitConversions.metersToInches(vel.vx + accel.ax*dt);
            yVel = UnitConversions.metersToInches(vel.vy + accel.ay*dt);
            turnRate = Math.toDegrees(vel.omega + accel.alpha*dt);
            xAccel = atEnd? 0.0: UnitConversions.metersToInches(accel.ax);
            yAccel = atEnd? 0.0: UnitConversions.metersToInches(accel.ay);
        }   //update

        /**
         * This method checks if the robot should be moving.
         *
         * @return true if it should, false if it should stand still.
         */
        boolean isMoving()
        {
            return Math.hypot(xVel, yVel) > MIN_VELOCITY || Math.abs(turnRate) > MIN_VELOCITY;
        }   //isMoving

        /**
         * This method calculates how far the robot is from where it should be.
         *
         * @param robotPose specifies where the robot is.
         * @return distance in inches.
         */
        double getPositionError(TrcPose2d robotPose)
        {
            return Math.hypot(x - robotPose.x, y - robotPose.y);
        }   //getPositionError

        /**
         * This method calculates the shortest turn to the target heading.
         *
         * @param robotPose specifies where the robot is, its heading can be more than a full turn.
         * @return heading error in degrees, positive if the robot must turn counterclockwise.
         */
        double getHeadingError(TrcPose2d robotPose)
        {
            return Math.IEEEremainder(heading - robotPose.angle, 360.0);
        }   //getHeadingError

        /**
         * This method calculates how fast the robot must drive: the planned velocity, what the wheels need to keep up
         * with the planned acceleration, and the correction of the error.
         *
         * @param robotPose specifies where the robot is.
         * @param params specifies the parameters of the drive.
         * @param velocity receives the velocity in field directions, in inches and degrees per second.
         */
        void calculate(TrcPose2d robotPose, Params params, ChassisVelocities velocity)
        {
            velocity.vx = xVel + params.accelerationTime*xAccel + params.positionKp*(x - robotPose.x);
            velocity.vy = yVel + params.accelerationTime*yAccel + params.positionKp*(y - robotPose.y);
            velocity.omega = turnRate + params.headingKp*getHeadingError(robotPose);
        }   //calculate

    }   //class Setpoint

}   //class TrajectoryDrive
