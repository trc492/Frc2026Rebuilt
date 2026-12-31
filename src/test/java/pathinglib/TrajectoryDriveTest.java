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

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;

import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcField;

/**
 * This class tests the calculation of TrajectoryDrive. Driving, cancel and timeout need the whole robot, the simulation
 * checks them (see sim.TrajectoryRunner).
 */
public class TrajectoryDriveTest
{
    private static final TrajectoryDrive.Params PARAMS = new TrajectoryDrive.Params().setGains(4.0, 5.0);
    private static final double TOLERANCE = 1.0e-6;

    /**
     * This method starts the WPILib simulation, because ChoreoLib crashes without it.
     */
    @BeforeAll
    public static void setUpAll()
    {
        HAL.initialize();
    }   //setUpAll

    /**
     * This method creates where the robot should be: at (100 in, 50 in), driving 40 in/s in X and -20 in/s in Y and
     * turning 90 degrees per second.
     *
     * @param heading specifies the heading in degrees.
     * @return trajectory sample.
     */
    private static HolonomicSample target(double heading)
    {
        return new HolonomicSample(
            0.0, new Pose2d(2.54, 1.27, Rotation2d.fromDegrees(heading)),
            new ChassisVelocities(1.016, -0.508, Math.PI/2.0), new ChassisAccelerations());
    }   //target

    /**
     * This method calculates the velocity for a robot that should be at the target.
     *
     * @param target specifies the trajectory sample.
     * @param robotPose specifies where the robot is.
     * @param params specifies the parameters.
     * @return velocity in inches and degrees per second.
     */
    private static ChassisVelocities calculate(
        HolonomicSample target, TrcPose2d robotPose, TrajectoryDrive.Params params)
    {
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();
        ChassisVelocities velocity = new ChassisVelocities();

        // The next sample only makes the target not the last one.
        setpoint.update(
            List.of(target, new HolonomicSample(1.0, target.pose, target.velocity, target.acceleration)), 0.0);
        setpoint.calculate(robotPose, params, velocity);
        return velocity;
    }   //calculate

    /**
     * This test compares the lookup with the one of WPILib, on a real trajectory every 5 ms and after its end.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void looksUpLikeWpilib() throws IOException
    {
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
        HolonomicTrajectory trajectory =
            ChoreoPath.load(
                Path.of("src/test/resources/pathinglib/turning_test.traj").toAbsolutePath().toString()).trajectory();
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();

        for (int i = 0; i < 300; i++)
        {
            HolonomicSample expected = trajectory.sampleAt(i*0.005);
            TrcPose2d pose = TrcPose2d.fromPose2d(expected.pose);

            setpoint.update(trajectory.getSamples(), i*0.005);
            assertEquals(pose.x, setpoint.x, TOLERANCE);
            assertEquals(pose.y, setpoint.y, TOLERANCE);
            assertEquals(0.0, setpoint.getHeadingError(pose), TOLERANCE);
            assertEquals(expected.velocity.vx/0.0254, setpoint.xVel, TOLERANCE);
            assertEquals(expected.velocity.vy/0.0254, setpoint.yVel, TOLERANCE);
            assertEquals(Math.toDegrees(expected.velocity.omega), setpoint.turnRate, TOLERANCE);
        }
        assertFalse(setpoint.isMoving());
    }   //looksUpLikeWpilib

    /**
     * This test checks that a robot at the right place drives with the planned velocity.
     */
    @Test
    public void drivesPlannedVelocity()
    {
        ChassisVelocities velocity =
            calculate(target(30.0), new TrcPose2d(100.0, 50.0, 30.0), PARAMS);

        assertEquals(40.0, velocity.vx, TOLERANCE);
        assertEquals(-20.0, velocity.vy, TOLERANCE);
        assertEquals(90.0, velocity.omega, TOLERANCE);
    }   //drivesPlannedVelocity

    /**
     * This test checks that the correction goes toward the target: 2 in in X, -3 in in Y, 4 degrees.
     */
    @Test
    public void correctsErrors()
    {
        ChassisVelocities velocity =
            calculate(target(30.0), new TrcPose2d(98.0, 53.0, 26.0), PARAMS);

        assertEquals(48.0, velocity.vx, TOLERANCE);
        assertEquals(-32.0, velocity.vy, TOLERANCE);
        assertEquals(110.0, velocity.omega, TOLERANCE);
    }   //correctsErrors

    /**
     * This test checks that the robot is told to drive ahead of the plan while it accelerates: 0.1 s at 50 in/s/s in X
     * and -100 in/s/s in Y.
     */
    @Test
    public void leadsWhileAccelerating()
    {
        HolonomicSample planned = target(30.0);
        ChassisVelocities velocity = calculate(
            new HolonomicSample(0.0, planned.pose, planned.velocity, new ChassisAccelerations(1.27, -2.54, 3.0)),
            new TrcPose2d(100.0, 50.0, 30.0),
            new TrajectoryDrive.Params().setGains(4.0, 5.0).setAccelerationTime(0.1));

        assertEquals(45.0, velocity.vx, TOLERANCE);
        assertEquals(-30.0, velocity.vy, TOLERANCE);
        assertEquals(90.0, velocity.omega, TOLERANCE);
    }   //leadsWhileAccelerating

    /**
     * This test checks that a robot at the end stands still, even if the last sample has an acceleration: -8.34 and
     * 3.43 m/s/s in this file.
     *
     * @throws IOException if the file can't be loaded.
     */
    @Test
    public void standsStillAtEnd() throws IOException
    {
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
        HolonomicTrajectory trajectory =
            ChoreoPath.load(
                Path.of("src/test/resources/pathinglib/choreo_sample.traj").toAbsolutePath().toString()).trajectory();
        TrajectoryDrive.Setpoint setpoint = new TrajectoryDrive.Setpoint();
        ChassisVelocities velocity = new ChassisVelocities();

        setpoint.update(trajectory.getSamples(), 2.0);
        setpoint.calculate(
            TrcPose2d.fromPose2d(trajectory.end().pose),
            new TrajectoryDrive.Params().setGains(4.0, 5.0).setAccelerationTime(0.1), velocity);
        assertEquals(0.0, Math.hypot(velocity.vx, velocity.vy), 0.01);
        assertEquals(0.0, velocity.omega, 0.01);
    }   //standsStillAtEnd

    /**
     * This test checks that the robot turns the short way: from 350 to 10 degrees, and after full turns.
     */
    @Test
    public void turnsShortWay()
    {
        assertEquals(
            190.0, calculate(target(10.0), new TrcPose2d(100.0, 50.0, 350.0), PARAMS).omega, TOLERANCE);
        assertEquals(
            -10.0, calculate(target(-10.0), new TrcPose2d(100.0, 50.0, 730.0), PARAMS).omega,
            TOLERANCE);
    }   //turnsShortWay

}   //class TrajectoryDriveTest
