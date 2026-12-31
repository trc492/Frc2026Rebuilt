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
 * This class remembers where a trajectory was interrupted. It creates the part where the robot stops, and the part that
 * is left when it comes back. The robot comes back standing still, so the rest starts slowly and gets faster until it
 * has its planned speed.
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
        double maxSpeed = 0.0;

        for (HolonomicSample sample: trajectory.getSamples())
        {
            if (sample.time >= rejoinTime)
            {
                maxSpeed = Math.max(maxSpeed, Math.hypot(sample.velocity.vx, sample.velocity.vy));
            }
        }

        return Math.max(UnitConversions.metersToInches(maxSpeed)/maxAcceleration, MIN_RAMP_TIME);
    }   //getRampTime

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
