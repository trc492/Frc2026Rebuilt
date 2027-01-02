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

import org.junit.jupiter.api.Test;

import trclib.pathdrive.TrcPose2d;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * This class tests what people are told to do with a robot that is not at its start position. The expected directions
 * are found by looking from the robot, not calculated.
 */
public class StartPoseCheckTest
{
    private final StartPoseCheck check = new StartPoseCheck(1.5, 2.0, 36.0);

    /**
     * This test checks a robot that is in the right place, also if its angle is a full turn away.
     */
    @Test
    public void acceptsRightPlace()
    {
        assertEquals(
            "OK, 1.0 in and 1.0 deg off",
            check.check(new TrcPose2d(101.0, 50.0, 91.0), new TrcPose2d(100.0, 50.0, 90.0)));
        assertEquals(
            "OK, 0.0 in and 1.0 deg off",
            new StartPoseCheck(1.5, 2.0, 36.0).check(
                new TrcPose2d(100.0, 50.0, -179.5), new TrcPose2d(100.0, 50.0, 539.5)));
    }   //acceptsRightPlace

    /**
     * This test checks the directions for a robot that faces along each axis of the field.
     */
    @Test
    public void tellsDirectionsOfRobot()
    {
        // It faces +X, and must go to +X and +Y: forward and left.
        assertEquals("Move 3.0 in forward, Move 4.0 in left", checkOnce(0.0, 0.0, 0.0, 3.0, 4.0, 0.0));
        // It faces +Y, so +X is on its right.
        assertEquals("Move 4.0 in forward, Move 3.0 in right", checkOnce(0.0, 0.0, 90.0, 3.0, 4.0, 90.0));
        // It faces -X, so +X is behind it and +Y on its right.
        assertEquals("Move 3.0 in back, Move 4.0 in right", checkOnce(0.0, 0.0, 180.0, 3.0, 4.0, 180.0));
    }   //tellsDirectionsOfRobot

    /**
     * This test checks the turning direction, also across 180 degrees. Counterclockwise is left.
     */
    @Test
    public void tellsShortTurn()
    {
        assertEquals("Turn 5.0 deg left", checkOnce(10.0, 10.0, 0.0, 10.0, 10.0, 5.0));
        assertEquals("Turn 4.0 deg left", checkOnce(10.0, 10.0, 178.0, 10.0, 10.0, -178.0));
        assertEquals("Turn 4.0 deg right", checkOnce(10.0, 10.0, -178.0, 10.0, 10.0, 178.0));
    }   //tellsShortTurn

    /**
     * This test checks a robot that is far away, e.g. on the side of the other alliance.
     */
    @Test
    public void suspectsWrongChoice()
    {
        assertEquals("Wrong auto or alliance? Move 300.0 in forward", checkOnce(0.0, 0.0, 0.0, 300.0, 0.0, 0.0));
    }   //suspectsWrongChoice

    /**
     * This test checks that missing and invalid values are reported, and that it recovers.
     */
    @Test
    public void reportsWhatIsMissing()
    {
        TrcPose2d pose = new TrcPose2d(10.0, 20.0, 30.0);

        assertEquals("This auto has no start position", check.check(pose, null));
        assertEquals("Can't see where the robot is", check.check(null, pose));
        assertEquals("Can't see where the robot is", check.check(new TrcPose2d(Double.NaN, 0.0, 0.0), pose));
        assertEquals("OK, 0.0 in and 0.0 deg off", check.check(pose, pose));
        assertThrows(IllegalArgumentException.class, () -> new StartPoseCheck(0.0, 2.0, 36.0));
    }   //reportsWhatIsMissing

    /**
     * This test checks that jitter is averaged, but a robot that somebody moves is followed right away. It also checks
     * that the poses of the caller are not changed.
     */
    @Test
    public void averagesJitter()
    {
        TrcPose2d start = new TrcPose2d(0.0, 0.0, 0.0);

        for (int i = 0; i < 100; i++)
        {
            // 2 inches to both sides is more than the tolerance.
            String text = check.check(new TrcPose2d(i%2 == 0? 2.0: -2.0, 0.0, i%2 == 0? 179.0: -179.0), start);
            if (i > 20) assertTrue(text.contains("Turn 1") && !text.contains("Move"), text);
        }
        TrcPose2d moved = new TrcPose2d(20.0, 0.0, 0.0);
        assertEquals("Move 20.0 in back", check.check(moved, start));
        check.check(new TrcPose2d(21.0, 0.0, 0.0), start);
        assertEquals(20.0, moved.x);
        assertEquals(0.0, start.x);
    }   //averagesJitter

    /**
     * This method checks one pose without anything before it.
     *
     * @param x specifies the X position of the robot in inches.
     * @param y specifies the Y position of the robot in inches.
     * @param angle specifies the heading of the robot in degrees.
     * @param startX specifies the X position where it should be in inches.
     * @param startY specifies the Y position where it should be in inches.
     * @param startAngle specifies the heading that it should have in degrees.
     * @return text.
     */
    private static String checkOnce(double x, double y, double angle, double startX, double startY, double startAngle)
    {
        return new StartPoseCheck(1.5, 2.0, 36.0).check(
            new TrcPose2d(x, y, angle), new TrcPose2d(startX, startY, startAngle));
    }   //checkOnce

    /**
     * This test checks that there is always a text with very small tolerances.
     */
    @Test
    public void showsSmallMoves()
    {
        StartPoseCheck check = new StartPoseCheck(0.5, 0.2, 36.0);

        assertEquals(
            "Move 0.4 in forward, Move 0.4 in right",
            check.check(new TrcPose2d(0.0, 0.0, 0.0), new TrcPose2d(0.4, -0.4, 0.0)));
        assertEquals("Turn 0.3 deg left", check.check(new TrcPose2d(0.0, 0.0, 0.0), new TrcPose2d(0.0, 0.0, 0.3)));
    }   //showsSmallMoves

}   //class StartPoseCheckTest
