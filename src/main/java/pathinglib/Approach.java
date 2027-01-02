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
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfileSample;
import org.wpilib.math.util.UnitConversions;

import java.util.ArrayList;
import java.util.List;

import trclib.pathdrive.TrcPose2d;

/**
 * This class is a straight drive that stops at a target. It gets to a target that is close to an obstacle, where no
 * route can go, and starts at a place away from the obstacle.
 */
class Approach
{
    private static final double SAMPLE_PERIOD = 0.02;       // in seconds
    // The closer the robot is to the target, the less it may be off to the side or turned. Otherwise it could hit what
    // is next to the target.
    private static final double MAX_SIDE_ERROR = 1.5;       // in inches
    private static final double MAX_SIDE_SLOPE = 0.25;      // in inches per inch of distance
    private static final double MAX_TURN_ERROR = 5.0;       // in degrees
    private static final double MAX_TURN_SLOPE = 0.5;       // in degrees per inch of distance
    // How far the robot may be past the target or before the start.
    private static final double MAX_DISTANCE_ERROR = 3.0;   // in inches
    private static final double MIN_LENGTH = 1.0e-3;        // in inches

    private final TrcPose2d startPose, targetPose;
    private final TrapezoidProfile.Constraints limits, turnLimits;
    private final double length;
    // Direction from the start to the target.
    private final double xDirection, yDirection;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param targetPose specifies the target field pose in inches and degrees.
     * @param startOffset specifies where the approach starts, seen from the robot at the target.
     * @param limits specifies the highest velocity and acceleration in inches and seconds.
     * @param turnLimits specifies the highest turn rate and turn acceleration in degrees and seconds.
     */
    Approach(
        TrcPose2d targetPose, TrcPose2d startOffset, TrapezoidProfile.Constraints limits,
        TrapezoidProfile.Constraints turnLimits)
    {
        this.targetPose = targetPose.clone();
        this.limits = limits;
        this.turnLimits = turnLimits;
        startPose = targetPose.addRelativePose(startOffset);
        length = startPose.distanceTo(targetPose);
        xDirection = length > MIN_LENGTH? (targetPose.x - startPose.x)/length: 1.0;
        yDirection = length > MIN_LENGTH? (targetPose.y - startPose.y)/length: 0.0;
    }   //Approach

    /**
     * This method returns where the approach starts.
     *
     * @return field pose in inches and degrees.
     */
    TrcPose2d getStartPose()
    {
        return startPose;
    }   //getStartPose

    /**
     * This method returns where the approach ends.
     *
     * @return field pose in inches and degrees.
     */
    TrcPose2d getTargetPose()
    {
        return targetPose;
    }   //getTargetPose

    /**
     * This method checks if the robot can drive straight to the target from where it is. It must be between the start
     * and the target, almost in line with them, and slow enough to stop at the target.
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @return true if it can, false if it has to go to the start first, also if a value is invalid (NaN).
     */
    boolean canStartFrom(TrcPose2d robotPose, TrcPose2d robotVelocity)
    {
        double distance = getForward(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
        double side = getSide(targetPose.x - robotPose.x, targetPose.y - robotPose.y);
        double turn = Math.IEEEremainder(targetPose.angle - robotPose.angle, 360.0);
        double distanceLeft = Math.max(distance, 0.0);
        double stopDistance =
            (robotVelocity.x*robotVelocity.x + robotVelocity.y*robotVelocity.y)/(2.0*limits.maxAcceleration);

        return distance >= -MAX_DISTANCE_ERROR && distance <= length + MAX_DISTANCE_ERROR &&
               Math.abs(side) <= MAX_SIDE_ERROR + MAX_SIDE_SLOPE*distanceLeft &&
               Math.abs(turn) <= MAX_TURN_ERROR + MAX_TURN_SLOPE*distanceLeft &&
               stopDistance <= distanceLeft + MAX_SIDE_ERROR;
    }   //canStartFrom

    /**
     * This method creates the drive to the target. The robot corrects its error to the side and its heading on the
     * way, and stops at the target.
     *
     * @param robotPose specifies where the robot is in inches and degrees.
     * @param robotVelocity specifies its velocity in field directions, in inches and degrees per second.
     * @return trajectory with field poses in the units of WPILib.
     */
    HolonomicTrajectory createTrajectory(TrcPose2d robotPose, TrcPose2d robotVelocity)
    {
        double dx = targetPose.x - robotPose.x, dy = targetPose.y - robotPose.y;
        TrapezoidProfile forward = TrapezoidProfile.generate(
            limits, new TrapezoidProfile.State(-getForward(dx, dy), getForward(robotVelocity.x, robotVelocity.y)),
            new TrapezoidProfile.State());
        TrapezoidProfile side = TrapezoidProfile.generate(
            limits, new TrapezoidProfile.State(-getSide(dx, dy), getSide(robotVelocity.x, robotVelocity.y)),
            new TrapezoidProfile.State());
        TrapezoidProfile turn = TrapezoidProfile.generate(
            turnLimits,
            new TrapezoidProfile.State(
                Math.IEEEremainder(robotPose.angle - targetPose.angle, 360.0), robotVelocity.angle),
            new TrapezoidProfile.State());
        double duration = Math.max(Math.max(forward.duration(), side.duration()), turn.duration());
        int steps = Math.max((int) Math.ceil(duration/SAMPLE_PERIOD), 1);
        List<HolonomicSample> samples = new ArrayList<>(steps + 1);

        for (int i = 0; i < steps; i++)
        {
            double time = duration*i/steps;

            samples.add(createSample(time, forward.sampleAt(time), side.sampleAt(time), turn.sampleAt(time)));
        }
        // The robot stands still at the end.
        samples.add(
            new HolonomicSample(
                Math.max(duration, SAMPLE_PERIOD), targetPose.toPose2d(), new ChassisVelocities(),
                new ChassisAccelerations()));

        return new HolonomicTrajectory(samples);
    }   //createTrajectory

    /**
     * This method creates a sample from the positions relative to the target.
     *
     * @param time specifies the time of the sample in seconds.
     * @param forward specifies the position in the direction of the approach.
     * @param side specifies the position to the left of it.
     * @param turn specifies the heading relative to the target.
     * @return sample with a field pose in the units of WPILib.
     */
    private HolonomicSample createSample(
        double time, TrapezoidProfileSample forward, TrapezoidProfileSample side, TrapezoidProfileSample turn)
    {
        return new HolonomicSample(
            time,
            new TrcPose2d(
                targetPose.x + toFieldX(forward.position, side.position),
                targetPose.y + toFieldY(forward.position, side.position),
                targetPose.angle + turn.position).toPose2d(),
            new ChassisVelocities(
                UnitConversions.inchesToMeters(toFieldX(forward.velocity, side.velocity)),
                UnitConversions.inchesToMeters(toFieldY(forward.velocity, side.velocity)),
                Math.toRadians(turn.velocity)),
            new ChassisAccelerations(
                UnitConversions.inchesToMeters(toFieldX(forward.acceleration, side.acceleration)),
                UnitConversions.inchesToMeters(toFieldY(forward.acceleration, side.acceleration)),
                Math.toRadians(turn.acceleration)));
    }   //createSample

    /**
     * This method returns the part of a field vector that is in the direction of the approach.
     *
     * @param x specifies the X part of the vector.
     * @param y specifies the Y part of the vector.
     * @return part in the direction of the approach.
     */
    private double getForward(double x, double y)
    {
        return x*xDirection + y*yDirection;
    }   //getForward

    /**
     * This method returns the part of a field vector that is to the left of the approach.
     *
     * @param x specifies the X part of the vector.
     * @param y specifies the Y part of the vector.
     * @return part to the left.
     */
    private double getSide(double x, double y)
    {
        return y*xDirection - x*yDirection;
    }   //getSide

    /**
     * This method returns the field X part of a vector.
     *
     * @param forward specifies the part in the direction of the approach.
     * @param side specifies the part to the left of it.
     * @return X part.
     */
    private double toFieldX(double forward, double side)
    {
        return forward*xDirection - side*yDirection;
    }   //toFieldX

    /**
     * This method returns the field Y part of a vector.
     *
     * @param forward specifies the part in the direction of the approach.
     * @param side specifies the part to the left of it.
     * @return Y part.
     */
    private double toFieldY(double forward, double side)
    {
        return forward*yDirection + side*xDirection;
    }   //toFieldY

}   //class Approach
