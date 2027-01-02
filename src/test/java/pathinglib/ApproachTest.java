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
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.trajectory.TrapezoidProfile;

import trclib.pathdrive.TrcPose2d;

/**
 * This class tests the slow straight drive to a target.
 */
public class ApproachTest
{
    private static final TrcPose2d STOPPED = new TrcPose2d();
    private static final TrapezoidProfile.Constraints TURN_LIMITS = new TrapezoidProfile.Constraints(90.0, 270.0);
    // The robot faces +Y at the target, and drives there from 24 inches behind.
    private final Approach approach = new Approach(
        new TrcPose2d(100.0, 50.0, 90.0), new TrcPose2d(-24.0, 0.0, 0.0),
        new TrapezoidProfile.Constraints(30.0, 60.0), TURN_LIMITS);

    /**
     * This test checks where the approach starts.
     */
    @Test
    public void startsBehindTheTarget()
    {
        assertEquals(100.0, approach.getStartPose().x, 1.0e-6);
        assertEquals(26.0, approach.getStartPose().y, 1.0e-6);
        assertEquals(90.0, approach.getStartPose().angle, 1.0e-6);
    }   //startsBehindTheTarget

    /**
     * This test checks from where the robot may drive straight to the target.
     */
    @Test
    public void startsOnlyInFrontOfTheTarget()
    {
        assertTrue(approach.canStartFrom(new TrcPose2d(100.0, 26.0, 90.0), STOPPED));
        assertTrue(approach.canStartFrom(new TrcPose2d(100.0, 26.0, 90.0 - 720.0), STOPPED));
        assertTrue(approach.canStartFrom(new TrcPose2d(105.0, 26.0, 100.0), STOPPED));
        // The same error to the side is too much close to the target.
        assertFalse(approach.canStartFrom(new TrcPose2d(105.0, 48.0, 90.0), STOPPED));
        assertFalse(approach.canStartFrom(new TrcPose2d(100.0, 48.0, 100.0), STOPPED));
        assertFalse(approach.canStartFrom(new TrcPose2d(100.0, 60.0, 90.0), STOPPED));
        assertFalse(approach.canStartFrom(new TrcPose2d(100.0, 0.0, 90.0), STOPPED));
        assertFalse(approach.canStartFrom(new TrcPose2d(Double.NaN, 26.0, 90.0), STOPPED));
        // It needs 30 inches to stop.
        assertFalse(approach.canStartFrom(new TrcPose2d(100.0, 26.0, 90.0), new TrcPose2d(0.0, 60.0, 0.0)));
    }   //startsOnlyInFrontOfTheTarget

    /**
     * This test checks the whole drive: where it starts and stops, that it is never too fast, that it doesn't go past
     * the target, and that the robot is in line before it is there.
     */
    @Test
    public void drivesStraightToTheTarget()
    {
        HolonomicTrajectory trajectory =
            approach.createTrajectory(new TrcPose2d(104.0, 26.0, 80.0), new TrcPose2d(0.0, 20.0, 0.0));
        TrcPose2d start = TrcPose2d.fromPose2d(trajectory.start().pose);
        TrcPose2d end = TrcPose2d.fromPose2d(trajectory.end().pose);

        assertEquals(104.0, start.x, 1.0e-6);
        assertEquals(26.0, start.y, 1.0e-6);
        assertEquals(80.0, start.angle, 1.0e-6);
        assertEquals(20.0, trajectory.start().velocity.vy/0.0254, 1.0e-6);
        assertEquals(100.0, end.x, 1.0e-6);
        assertEquals(50.0, end.y, 1.0e-6);
        assertEquals(90.0, end.angle, 1.0e-6);
        assertEquals(0.0, trajectory.end().velocity.vy, 1.0e-9);

        HolonomicSample previous = null;
        for (HolonomicSample sample: trajectory.getSamples())
        {
            TrcPose2d pose = TrcPose2d.fromPose2d(sample.pose);

            assertTrue(pose.y <= 50.0 + 1.0e-6, "past the target at " + sample.time);
            assertTrue(Math.abs(sample.velocity.vy)/0.0254 <= 30.0 + 1.0e-6, "too fast at " + sample.time);
            if (pose.y > 44.0) assertEquals(100.0, pose.x, 0.5, "not in line at " + sample.time);
            if (previous != null)
            {
                TrcPose2d previousPose = TrcPose2d.fromPose2d(previous.pose);
                double distance = (sample.velocity.vy + previous.velocity.vy)/2.0/0.0254*(sample.time - previous.time);

                // The velocity belongs to the positions.
                assertEquals(pose.y - previousPose.y, distance, 0.02, "jump at " + sample.time);
            }
            previous = sample;
        }
    }   //drivesStraightToTheTarget

    /**
     * This test checks that a robot that is at the target already gets a trajectory that can be driven.
     */
    @Test
    public void handlesNoDistance()
    {
        HolonomicTrajectory trajectory =
            approach.createTrajectory(new TrcPose2d(100.0, 50.0, 90.0), STOPPED);
        Approach noLength = new Approach(
            new TrcPose2d(100.0, 50.0, 90.0), STOPPED, new TrapezoidProfile.Constraints(30.0, 60.0),
            TURN_LIMITS);

        assertTrue(trajectory.duration() > 0.0 && trajectory.duration() < 0.1);
        assertTrue(noLength.canStartFrom(new TrcPose2d(100.5, 50.5, 90.0), STOPPED));
    }   //handlesNoDistance

}   //class ApproachTest
