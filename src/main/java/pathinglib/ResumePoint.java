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
import java.util.function.Predicate;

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
    private static final double MAX_JOIN_TIME = 4.0;        // in seconds
    private static final double JOIN_DELAY_STEP = 0.1;      // in seconds
    // The target on the trajectory waits if the robot is this far away. A short distance brings the robot back to where
    // it left, a long one lets it cut the corner.
    private static final double[] MAX_TARGET_DISTANCES = {24.0, 32.0, 60.0};    // in inches
    private static final double MAX_TARGET_TURN = 60.0;     // in degrees
    // The robot is back if it is this close. TrajectoryDrive corrects the rest.
    private static final double MAX_JOIN_DISTANCE = 1.5;    // in inches
    private static final double MAX_JOIN_TURN = 5.0;        // in degrees
    private static final double MAX_JOIN_VELOCITY = 15.0;   // in inches per second
    private static final double MAX_JOIN_TURN_RATE = 45.0;  // in degrees per second
    private static final double APPROACH_KP = 8.0;          // per second
    // A place of the trajectory is missed if the robot doesn't get this close to it, about half of its size.
    private static final double MAX_MISS_DISTANCE = 12.0;   // in inches
    private static final double MAX_MISS_TURN = 45.0;       // in degrees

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
     * This class contains one way back to the trajectory.
     *
     * @param joined specifies the trajectory with the way back and the rest.
     * @param missed specifies how much of the original trajectory the robot misses in inches.
     */
    private record WayBack(ResumePoint joined, double missed)
    {
    }   //record WayBack

    /**
     * This method finds where to come back to the trajectory: at the closest place that the robot has not passed yet,
     * plus a bit more so that it doesn't have to turn back.
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param lookaheadTime specifies how much later than the closest place in seconds.
     * @return time in the trajectory in seconds, its end at the latest.
     */
    double findRejoinTime(TrcPose2d robotPose, double lookaheadTime)
    {
        double closestTime = time, minDistance = Double.POSITIVE_INFINITY;

        for (HolonomicSample sample: trajectory.getSamples())
        {
            double distance = TrcPose2d.fromPose2d(sample.pose).distanceTo(robotPose);

            if (sample.time >= time && distance < minDistance)
            {
                minDistance = distance;
                closestTime = sample.time;
            }
        }

        return Math.min(closestTime + lookaheadTime, trajectory.duration());
    }   //findRejoinTime

    /**
     * This method brings a moving robot back without stopping. It calculates how a robot moves that starts with the
     * velocity it has and always steers to a target on the trajectory. The target waits while the robot is far away,
     * and goes faster the closer it gets, so the robot comes back at speed. Of several such ways it takes the fastest
     * one that doesn't miss too much of the trajectory. If all of them miss more, it takes the one that misses least.
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @param limits specifies what the robot can do.
     * @param lookaheadTime specifies how much later than the interruption the robot may come back in seconds.
     * @param maxMissed specifies how much of the trajectory the robot may miss to be faster in inches.
     * @param isFree specifies the method that checks if the way back stays away from the obstacles.
     * @return trajectory with the way back and the rest, its time starts at 0. Null if there is no free way.
     */
    ResumePoint join(
        TrcPose2d robotPose, TrcPose2d robotVelocity, JoinLimits limits, double lookaheadTime, double maxMissed,
        Predicate<List<HolonomicSample>> isFree)
    {
        WayBack best = null;

        for (double targetDistance: MAX_TARGET_DISTANCES)
        {
            for (double delay = 0.0; delay <= lookaheadTime; delay += JOIN_DELAY_STEP)
            {
                // Once a way misses little enough, only faster ones are interesting.
                double maxDuration =
                    best != null && best.missed <= maxMissed?
                        best.joined.trajectory.duration(): Double.POSITIVE_INFINITY;
                WayBack wayBack = joinAt(
                    robotPose, robotVelocity, limits, Math.min(time + delay, trajectory.duration()), targetDistance,
                    maxDuration, isFree);

                if (wayBack != null &&
                    (best == null || wayBack.missed <= maxMissed || wayBack.missed < best.missed))
                {
                    best = wayBack;
                }
            }
        }

        return best != null? best.joined: null;
    }   //join

    /**
     * This method calculates the way back to one place of the trajectory.
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @param limits specifies what the robot can do.
     * @param startTime specifies the time in the trajectory where the target starts in seconds.
     * @param maxTargetDistance specifies the distance to the robot where the target waits in inches.
     * @param maxDuration specifies how long the way back and the rest may take in seconds.
     * @param isFree specifies the method that checks if the way back stays away from the obstacles.
     * @return trajectory with the way back and the rest, null if it takes too long or is not free.
     */
    private WayBack joinAt(
        TrcPose2d robotPose, TrcPose2d robotVelocity, JoinLimits limits, double startTime,
        double maxTargetDistance, double maxDuration, Predicate<List<HolonomicSample>> isFree)
    {
        List<HolonomicSample> samples = new ArrayList<>();
        TrcPose2d pose = robotPose.clone(), velocity = robotVelocity.clone();
        // The planned speeds are ones that the robot can drive.
        double maxVelocity = Math.max(getMaxVelocity(startTime), Math.hypot(velocity.x, velocity.y));
        double targetTime = startTime, joinTime = 0.0;
        boolean joined = false;

        // The target is never faster than planned, so a way that is too slow already can't get faster again.
        while (!joined && joinTime < MAX_JOIN_TIME && joinTime + trajectory.duration() - targetTime < maxDuration)
        {
            HolonomicSample target = trajectory.sampleAt(targetTime);
            TrcPose2d targetPose = TrcPose2d.fromPose2d(target.pose);
            double dx = targetPose.x - pose.x, dy = targetPose.y - pose.y, distance = Math.hypot(dx, dy);
            double turn = Math.IEEEremainder(targetPose.angle - pose.angle, 360.0);
            // Fraction of the planned speed of the target.
            double speed = targetTime >= trajectory.duration()? 0.0: Math.max(
                1.0 - Math.max(distance/maxTargetDistance, Math.abs(turn)/MAX_TARGET_TURN), 0.0);
            double approach = distance > 0.0? getApproachSpeed(distance, limits.acceleration)/distance: 0.0;
            double plannedXVel = UnitConversions.metersToInches(target.velocity.vx);
            double plannedYVel = UnitConversions.metersToInches(target.velocity.vy);
            double xVel = speed*plannedXVel + approach*dx;
            double yVel = speed*plannedYVel + approach*dy;
            double turnRate = Math.clamp(
                speed*Math.toDegrees(target.velocity.omega) +
                Math.copySign(getApproachSpeed(Math.abs(turn), limits.turnAcceleration), turn),
                -limits.turnVelocity, limits.turnVelocity);
            double scale = Math.min(maxVelocity/Math.max(Math.hypot(xVel, yVel), maxVelocity), 1.0);
            // A wheel gets the velocity of the robot and the one of the turn. Reduce both if it is too much.
            double wheelScale = getWheelScale(
                scale*Math.hypot(xVel, yVel), turnRate, limits.turnRadius, limits.wheelVelocity);
            double xAccel = (xVel*scale*wheelScale - velocity.x)/SAMPLE_PERIOD;
            double yAccel = (yVel*scale*wheelScale - velocity.y)/SAMPLE_PERIOD;
            double turnAccel = Math.clamp(
                (turnRate*wheelScale - velocity.angle)/SAMPLE_PERIOD, -limits.turnAcceleration,
                limits.turnAcceleration);
            double accelScale = getWheelScale(
                Math.hypot(xAccel, yAccel), turnAccel, limits.turnRadius, limits.acceleration);

            // At the end of the trajectory there is nothing left to drive, so the velocity doesn't matter.
            joined =
                distance <= MAX_JOIN_DISTANCE && Math.abs(turn) <= MAX_JOIN_TURN &&
                (targetTime >= trajectory.duration() ||
                 Math.hypot(plannedXVel - velocity.x, plannedYVel - velocity.y) <= MAX_JOIN_VELOCITY &&
                 Math.abs(Math.toDegrees(target.velocity.omega) - velocity.angle) <= MAX_JOIN_TURN_RATE);
            if (!joined)
            {
                xAccel *= accelScale;
                yAccel *= accelScale;
                turnAccel *= accelScale;
                samples.add(
                    new HolonomicSample(
                        joinTime, pose.toPose2d(), toChassisVelocities(velocity),
                        new ChassisAccelerations(
                            UnitConversions.inchesToMeters(xAccel), UnitConversions.inchesToMeters(yAccel),
                            Math.toRadians(turnAccel))));
                pose.x += (velocity.x + xAccel*SAMPLE_PERIOD/2.0)*SAMPLE_PERIOD;
                pose.y += (velocity.y + yAccel*SAMPLE_PERIOD/2.0)*SAMPLE_PERIOD;
                pose.angle += (velocity.angle + turnAccel*SAMPLE_PERIOD/2.0)*SAMPLE_PERIOD;
                velocity.x += xAccel*SAMPLE_PERIOD;
                velocity.y += yAccel*SAMPLE_PERIOD;
                velocity.angle += turnAccel*SAMPLE_PERIOD;
                joinTime += SAMPLE_PERIOD;
                targetTime = Math.min(targetTime + speed*SAMPLE_PERIOD, trajectory.duration());
            }
        }

        if (!joined || !isFree.test(samples)) return null;

        ResumePoint wayAndRest = append(samples, joinTime, targetTime);
        return new WayBack(wayAndRest, getMissedDistance(wayAndRest, targetTime));
    }   //joinAt

    /**
     * This method adds the rest of the trajectory to the way back.
     *
     * @param samples specifies the samples of the way back.
     * @param joinTime specifies how long the way back takes in seconds.
     * @param restTime specifies the time in the trajectory where the rest starts in seconds.
     * @return trajectory with both. The markers before the rest come where the rest starts.
     */
    private ResumePoint append(List<HolonomicSample> samples, double joinTime, double restTime)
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
     * This method calculates how much of the trajectory the robot misses on its way back, e.g. game pieces there.
     *
     * @param joined specifies the trajectory with the way back and the rest.
     * @param restTime specifies the time in this trajectory where the rest starts in seconds.
     * @return length of the missed part in inches.
     */
    private double getMissedDistance(ResumePoint joined, double restTime)
    {
        List<TrcPose2d> driven =
            joined.trajectory.getSamples().stream().map(sample -> TrcPose2d.fromPose2d(sample.pose)).toList();
        TrcPose2d previous = null;
        double missed = 0.0;

        for (HolonomicSample sample: trajectory.getSamples())
        {
            if (sample.time >= time && sample.time <= restTime)
            {
                TrcPose2d planned = TrcPose2d.fromPose2d(sample.pose);

                if (previous != null && driven.stream().noneMatch(
                        pose -> pose.distanceTo(planned) <= MAX_MISS_DISTANCE &&
                                Math.abs(Math.IEEEremainder(pose.angle - planned.angle, 360.0)) <= MAX_MISS_TURN))
                {
                    missed += planned.distanceTo(previous);
                }
                previous = planned;
            }
        }

        return missed;
    }   //getMissedDistance

    /**
     * This method calculates how fast the robot may get closer to a target and still stop there.
     *
     * @param distance specifies the distance to the target.
     * @param acceleration specifies the highest acceleration.
     * @return speed, in the unit of the distance per second.
     */
    private static double getApproachSpeed(double distance, double acceleration)
    {
        // Close to the target the speed falls evenly with the distance, or it would never settle.
        return Math.min(APPROACH_KP*distance, Math.sqrt(acceleration*distance));
    }   //getApproachSpeed

    /**
     * This method calculates how much of a movement the wheels can do. It works for velocities and accelerations.
     *
     * @param movement specifies how fast the robot moves in inches per second (squared).
     * @param turn specifies how fast it turns in degrees per second (squared).
     * @param turnRadius specifies the distance from the center of the robot to a wheel in inches.
     * @param limit specifies what a wheel can do in inches per second (squared).
     * @return fraction of both that is possible, 1.0 for all of it.
     */
    private static double getWheelScale(double movement, double turn, double turnRadius, double limit)
    {
        return limit/Math.max(movement + Math.toRadians(Math.abs(turn))*turnRadius, limit);
    }   //getWheelScale

    /**
     * This method converts a velocity to the units of WPILib.
     *
     * @param velocity specifies the velocity in inches and degrees per second.
     * @return velocity in the same directions.
     */
    private static ChassisVelocities toChassisVelocities(TrcPose2d velocity)
    {
        return new ChassisVelocities(
            UnitConversions.inchesToMeters(velocity.x), UnitConversions.inchesToMeters(velocity.y),
            Math.toRadians(velocity.angle));
    }   //toChassisVelocities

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
