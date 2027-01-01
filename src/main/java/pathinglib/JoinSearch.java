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

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.util.ArrayList;
import java.util.List;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcPeriodicThread;
import trclib.timer.TrcTimer;

/**
 * This class calculates the way of a moving robot into a trajectory (see ResumePoint.join) on a thread of its own. That
 * can take longer than a loop of the main robot thread, so it must not run there.
 */
class JoinSearch
{
    private static final long THREAD_INTERVAL = 10;         // in msec
    // About how long it takes until the result is used. The robot keeps moving in the meantime.
    private static final double LEAD_TIME = 0.02;           // in seconds
    private static final int WARM_UP_SAMPLES = 200;
    private static final int WARM_UP_COUNT = 30;

    /**
     * This class contains what one search must find.
     *
     * @param point specifies the trajectory and the time in it where the robot may come back.
     * @param startPose specifies the field pose where the way starts in inches and degrees.
     * @param startVelocity specifies the velocity there in field directions, in inches and degrees per second.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
     */
    private record Request(ResumePoint point, TrcPose2d startPose, TrcPose2d startVelocity, double missedPathCost)
    {
    }   //record Request

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final String instanceName;
    private final ResumePoint.JoinLimits limits;
    private final double lookaheadTime;
    private final RoutePlanner routePlanner;
    private final TrcDataLog.DoubleEntry durationEntry;
    // Guarded by the lock of this object.
    private Request request = null;
    private ResumePoint result = null;

    /**
     * Constructor: Creates an instance of the object. It takes a while, so create it when the robot program starts.
     *
     * @param instanceName specifies the instance name.
     * @param limits specifies what the robot can do.
     * @param lookaheadTime specifies how much later than the interruption the robot may come back in seconds.
     * @param routePlanner specifies the object that knows the obstacles.
     */
    JoinSearch(String instanceName, ResumePoint.JoinLimits limits, double lookaheadTime, RoutePlanner routePlanner)
    {
        this.instanceName = instanceName;
        this.limits = limits;
        this.lookaheadTime = lookaheadTime;
        this.routePlanner = routePlanner;
        durationEntry = new TrcDataLog.DoubleEntry(instanceName + "/duration", "s");

        warmUp();
        TrcPeriodicThread<Object> searchThread = new TrcPeriodicThread<>(instanceName, this::searchTask, null);
        searchThread.setProcessingInterval(THREAD_INTERVAL);
        searchThread.setTaskEnabled(true);
    }   //JoinSearch

    /**
     * This method calculates some ways back to a trajectory and drops them. The first ones of a program take much
     * longer than all others, and in a match they would come too late.
     */
    private void warmUp()
    {
        ChassisVelocities velocity = new ChassisVelocities(2.0, 0.0, 0.0);
        List<HolonomicSample> samples = new ArrayList<>();

        for (int i = 0; i <= WARM_UP_SAMPLES; i++)
        {
            double time = 0.02*i;
            samples.add(
                new HolonomicSample(
                    time, new Pose2d(velocity.vx*time, 0.0, Rotation2d.ZERO), velocity, new ChassisAccelerations()));
        }

        ResumePoint point = new ResumePoint(new HolonomicTrajectory(samples), List.of(), 0.0);
        for (int i = 0; i < WARM_UP_COUNT; i++)
        {
            point.join(
                new TrcPose2d(0.0, 40.0, 60.0), new TrcPose2d(-80.0, 0.0, 0.0), limits, lookaheadTime, 0.0,
                routePlanner::isBlocked);
        }
    }   //warmUp

    /**
     * This method starts a search and returns right away. It replaces a search that is still running.
     *
     * @param point specifies the trajectory and the time in it where the robot may come back.
     * @param robotPose specifies where the robot is now in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
     */
    synchronized void start(ResumePoint point, TrcPose2d robotPose, TrcPose2d robotVelocity, double missedPathCost)
    {
        TrcPose2d startPose = new TrcPose2d(
            robotPose.x + robotVelocity.x*LEAD_TIME, robotPose.y + robotVelocity.y*LEAD_TIME,
            robotPose.angle + robotVelocity.angle*LEAD_TIME);

        result = null;
        request = new Request(point, startPose, robotVelocity.clone(), missedPathCost);
    }   //start

    /**
     * This method checks if the search is done.
     *
     * @return true if it is done, false if it is still running.
     */
    synchronized boolean isDone()
    {
        return request == null;
    }   //isDone

    /**
     * This method returns the way that was found.
     *
     * @return trajectory with the way and the rest, its time starts at 0. Null if there is no free way, or if the
     *         search is not done.
     */
    synchronized ResumePoint getResult()
    {
        return result;
    }   //getResult

    /**
     * This method runs on the search thread. It works on one request until it is done.
     *
     * @param context specifies the context of the thread (not used).
     */
    private void searchTask(Object context)
    {
        Request currRequest;
        ResumePoint newResult = null;

        synchronized (this)
        {
            currRequest = request;
        }
        if (currRequest == null) return;

        double startTime = TrcTimer.getCurrentTime();
        try
        {
            newResult = currRequest.point.join(
                currRequest.startPose, currRequest.startVelocity, limits, lookaheadTime, currRequest.missedPathCost,
                routePlanner::isBlocked);
        }
        catch (RuntimeException e)
        {
            // It must not end the thread or the robot program. The robot can still stop and search a route.
            tracer.traceErr(instanceName, "Search failed: " + e);
        }
        durationEntry.append(TrcTimer.getCurrentTime() - startTime);

        synchronized (this)
        {
            // Another search may have replaced this one.
            if (request == currRequest)
            {
                request = null;
                result = newResult;
            }
        }
    }   //searchTask

}   //class JoinSearch
