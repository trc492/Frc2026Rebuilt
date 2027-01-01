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

import java.util.ArrayList;
import java.util.List;

import trclib.pathdrive.TrcPose2d;

/**
 * This class remembers where a trajectory was interrupted. It creates the way of a moving robot back into it. If that
 * isn't possible, it creates the part where the robot stops, and the part that is left when it comes back standing
 * still. Then the rest starts slowly and gets faster until it has its planned speed.
 *
 * @param trajectory specifies the interrupted trajectory with field poses, in the units of WPILib.
 * @param markers specifies all its markers sorted by time.
 * @param time specifies the time in the trajectory when it was interrupted in seconds.
 */
public record ResumePoint(HolonomicTrajectory trajectory, List<TrajectoryDrive.Marker> markers, double time)
{
    private static final double SAMPLE_PERIOD = 0.02;       // in seconds
    private static final double MIN_RAMP_TIME = 0.1;        // in seconds

    /**
     * This class contains what the robot can do when it comes back without stopping. The same wheels move and turn the
     * robot, so it can't do both as fast as one of them alone.
     *
     * @param wheelVelocity specifies the highest velocity of a wheel in inches per second.
     * @param acceleration specifies the highest acceleration of a wheel in inches per second squared.
     * @param turnRadius specifies the distance from the center of the robot to a wheel in inches.
     * @param turnVelocity specifies the highest turn rate in degrees per second.
     * @param turnAcceleration specifies the highest turn acceleration in degrees per second squared.
     */
    record JoinLimits(
        double wheelVelocity, double acceleration, double turnRadius, double turnVelocity, double turnAcceleration)
    {
    }   //record JoinLimits

    /**
     * This method finds where a route should come back to the trajectory. It estimates how long the robot takes in a
     * straight line, how much of the trajectory that saves and how much of it the robot misses.
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param maxVelocity specifies how fast the robot can drive in inches per second.
     * @param lookaheadTime specifies how much later than the interruption the robot may come back in seconds.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
     * @return time in the trajectory in seconds, its end at the latest.
     */
    double findRejoinTime(TrcPose2d robotPose, double maxVelocity, double lookaheadTime, double missedPathCost)
    {
        TrcPose2d previous = TrcPose2d.fromPose2d(trajectory.sampleAt(time).pose);
        double bestTime = time, minCost = previous.distanceTo(robotPose)/maxVelocity, skipped = 0.0;

        for (HolonomicSample sample: trajectory.getSamples())
        {
            if (sample.time > time && sample.time <= time + lookaheadTime)
            {
                TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);

                skipped += pose.distanceTo(previous);
                double cost =
                    pose.distanceTo(robotPose)/maxVelocity + missedPathCost*skipped - (sample.time - time);
                if (cost < minCost)
                {
                    minCost = cost;
                    bestTime = sample.time;
                }
                previous = pose;
            }
        }

        return bestTime;
    }   //findRejoinTime

    /**
     * This method brings a moving robot back without stopping (see JoinPlanner).
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @param limits specifies what the robot can do.
     * @param lookaheadTime specifies how much later than the interruption the robot may come back in seconds.
     * @param missedPathCost specifies how many seconds the robot may lose to not miss an inch of the trajectory.
     * @param obstacles specifies the map.
     * @return trajectory with the way back and the rest, its time starts at 0. Null if there is no free way.
     */
    ResumePoint join(
        TrcPose2d robotPose, TrcPose2d robotVelocity, JoinLimits limits, double lookaheadTime, double missedPathCost,
        JoinPlanner.Obstacles obstacles)
    {
        return new JoinPlanner(
            this, robotPose, robotVelocity, limits, missedPathCost, obstacles).findBest(lookaheadTime);
    }   //join

    /**
     * This method adds the rest of the trajectory to the way back.
     *
     * @param samples specifies the samples of the way back.
     * @param joinTime specifies how long the way back takes in seconds.
     * @param restTime specifies the time in the trajectory where the rest starts in seconds.
     * @return trajectory with both. The markers before the rest come where the rest starts.
     */
    ResumePoint append(List<HolonomicSample> samples, double joinTime, double restTime)
    {
        double delay = joinTime - restTime;

        samples.add(shift(trajectory.sampleAt(restTime), joinTime));
        for (HolonomicSample sample: trajectory.getSamples())
        {
            if (sample.time > restTime) samples.add(shift(sample, sample.time + delay));
        }

        return new ResumePoint(
            new HolonomicTrajectory(samples),
            markers.stream().filter(marker -> marker.time() >= time).map(
                marker -> new TrajectoryDrive.Marker(
                    marker.name(), Math.max(marker.time(), restTime) + delay, marker.event())).toList(),
            0.0);
    }   //append

    /**
     * This method moves a sample to another time.
     *
     * @param sample specifies the sample.
     * @param newTime specifies the new time in seconds.
     * @return new sample.
     */
    private static HolonomicSample shift(HolonomicSample sample, double newTime)
    {
        return new HolonomicSample(newTime, sample.pose, sample.velocity, sample.acceleration);
    }   //shift

    /**
     * This method creates the part where the robot stops. It stays on the way of the trajectory, because that is known
     * to be free.
     *
     * @param acceleration specifies how fast the robot stops in inches per second squared.
     * @return trajectory from the interruption until the robot stands still, its time starts at 0.
     */
    HolonomicTrajectory createStop(double acceleration)
    {
        ChassisVelocities startVelocity = trajectory.sampleAt(time).velocity;
        double stopTime = Math.max(
            UnitConversions.metersToInches(Math.hypot(startVelocity.vx, startVelocity.vy))/acceleration,
            MIN_RAMP_TIME);
        int steps = (int) Math.ceil(stopTime/SAMPLE_PERIOD);
        List<HolonomicSample> samples = new ArrayList<>(steps + 1);

        for (int i = 0; i <= steps; i++)
        {
            double currTime = stopTime*i/steps;
            // Fraction of the planned speed. It falls evenly, so the robot gets half as far as planned.
            double speed = 1.0 - currTime/stopTime;

            samples.add(
                scaleSpeed(
                    trajectory.sampleAt(time + currTime - currTime*currTime/(2.0*stopTime)), currTime, speed,
                    -1.0/stopTime));
        }

        return new HolonomicTrajectory(samples);
    }   //createStop

    /**
     * This method creates the rest of the trajectory.
     *
     * @param rejoinTime specifies the time in the trajectory where the rest starts in seconds, before its end.
     * @param maxAcceleration specifies the acceleration that is added to the planned one in inches per second squared.
     * @return rest of the trajectory, its time starts at 0.
     */
    HolonomicTrajectory createRest(double rejoinTime, double maxAcceleration)
    {
        double rampTime = getRampTime(rejoinTime, maxAcceleration);
        double duration = toRestTime(trajectory.duration() - rejoinTime, rampTime);
        int steps = Math.max((int) Math.ceil(duration/SAMPLE_PERIOD), 1);
        List<HolonomicSample> samples = new ArrayList<>(steps + 1);

        for (int i = 0; i <= steps; i++)
        {
            double restTime = duration*i/steps;
            // Fraction of the planned speed, and how fast it rises.
            double speed = Math.min(restTime/rampTime, 1.0);
            double rise = restTime < rampTime? 1.0/rampTime: 0.0;
            double plannedTime =
                restTime < rampTime? restTime*restTime/(2.0*rampTime): restTime - rampTime/2.0;

            samples.add(scaleSpeed(trajectory.sampleAt(rejoinTime + plannedTime), restTime, speed, rise));
        }

        return new HolonomicTrajectory(samples);
    }   //createRest

    /**
     * This method creates the markers of the rest. They keep their events.
     *
     * @param rejoinTime specifies the time in the trajectory where the rest starts in seconds.
     * @param maxAcceleration specifies the same acceleration as for createRest.
     * @return markers that are not before the rest, sorted by time.
     */
    List<TrajectoryDrive.Marker> createRestMarkers(double rejoinTime, double maxAcceleration)
    {
        double rampTime = getRampTime(rejoinTime, maxAcceleration);

        return markers.stream().filter(marker -> marker.time() >= rejoinTime).map(
            marker -> new TrajectoryDrive.Marker(
                marker.name(), toRestTime(marker.time() - rejoinTime, rampTime), marker.event())).toList();
    }   //createRestMarkers

    /**
     * This method changes how fast the robot drives through a planned place.
     *
     * @param planned specifies the planned sample.
     * @param newTime specifies the time of the new sample in seconds.
     * @param speed specifies the fraction of the planned speed.
     * @param rise specifies how fast this fraction rises per second, negative if it falls.
     * @return new sample.
     */
    private static HolonomicSample scaleSpeed(HolonomicSample planned, double newTime, double speed, double rise)
    {
        ChassisVelocities vel = planned.velocity;
        ChassisAccelerations accel = planned.acceleration;

        return new HolonomicSample(
            newTime, planned.pose, vel.times(speed),
            new ChassisAccelerations(
                accel.ax*speed*speed + vel.vx*rise, accel.ay*speed*speed + vel.vy*rise,
                accel.alpha*speed*speed + vel.omega*rise));
    }   //scaleSpeed

    /**
     * This method calculates how long the rest needs to get to its planned speed.
     *
     * @param rejoinTime specifies the time in the trajectory where the rest starts in seconds.
     * @param maxAcceleration specifies the acceleration that is added to the planned one in inches per second squared.
     * @return time in seconds.
     */
    private double getRampTime(double rejoinTime, double maxAcceleration)
    {
        return Math.max(getMaxVelocity(rejoinTime)/maxAcceleration, MIN_RAMP_TIME);
    }   //getRampTime

    /**
     * This method returns the highest planned speed of a part of the trajectory.
     *
     * @param startTime specifies the time in the trajectory where the part starts in seconds.
     * @return speed in inches per second.
     */
    private double getMaxVelocity(double startTime)
    {
        double maxSpeed = 0.0;

        for (HolonomicSample sample: trajectory.getSamples())
        {
            if (sample.time >= startTime)
            {
                maxSpeed = Math.max(maxSpeed, Math.hypot(sample.velocity.vx, sample.velocity.vy));
            }
        }

        return UnitConversions.metersToInches(maxSpeed);
    }   //getMaxVelocity

    /**
     * This method converts a duration of the original trajectory to one of the rest. While the speed rises evenly
     * from 0 to the planned one, only half of the planned way is done.
     *
     * @param plannedTime specifies the time since the start of the rest at planned speed in seconds.
     * @param rampTime specifies how long the speed rises in seconds.
     * @return time since the start of the rest in seconds.
     */
    private static double toRestTime(double plannedTime, double rampTime)
    {
        return plannedTime < rampTime/2.0? Math.sqrt(2.0*rampTime*plannedTime): plannedTime + rampTime/2.0;
    }   //toRestTime

}   //record ResumePoint
