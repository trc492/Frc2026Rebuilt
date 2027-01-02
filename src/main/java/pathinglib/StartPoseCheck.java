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

import java.util.Locale;

import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2d;

/**
 * This class checks before a match if the robot was placed where its autonomous starts, and tells people how to move it.
 * It doesn't know the game, the field or the cameras: the caller tells it where the robot is and where it should be.
 * It never moves the robot. Directions are the ones of the robot: forward is where its front points.
 */
public class StartPoseCheck
{
    // Camera poses jitter, so a new one only counts this much.
    private static final double NEW_POSE_WEIGHT = 0.2;
    // Somebody moved the robot if a new pose is this far away from the average, so the average starts again.
    private static final double MAX_JITTER_DISTANCE = 6.0;  // in inches
    private static final double MAX_JITTER_TURN = 10.0;     // in degrees
    // Smaller corrections are not worth mentioning next to a larger one.
    private static final double MIN_MOVE = 0.5;             // in inches
    private static final double MIN_TURN = 0.5;             // in degrees

    private final double positionTolerance;
    private final double headingTolerance;
    private final double maxDistance;
    private TrcPose2d averagePose = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param positionTolerance specifies how far off the robot may be in inches. Use more than the error of the
     *        cameras.
     * @param headingTolerance specifies how far it may be turned in degrees.
     * @param maxDistance specifies the distance in inches from which on it is more likely that the wrong autonomous or
     *        alliance was chosen.
     */
    public StartPoseCheck(double positionTolerance, double headingTolerance, double maxDistance)
    {
        if (!(positionTolerance > 0.0 && headingTolerance > 0.0 && maxDistance > positionTolerance))
        {
            throw new IllegalArgumentException(
                "StartPoseCheck: the tolerances must be positive and maxDistance larger than positionTolerance.");
        }

        this.positionTolerance = positionTolerance;
        this.headingTolerance = headingTolerance;
        this.maxDistance = maxDistance;
    }   //StartPoseCheck

    /**
     * This method compares where the robot is with where it should be. Call it periodically while the robot waits.
     *
     * @param robotPose specifies the measured field pose in inches and degrees, null if there is none now.
     * @param startPose specifies the field pose where the autonomous starts, null if it has none.
     * @return text for the dashboard.
     */
    public String check(TrcPose2d robotPose, TrcPose2d startPose)
    {
        String text;

        updateAverage(robotPose);
        if (startPose == null)
        {
            text = "This auto has no start position";
        }
        else if (averagePose == null)
        {
            text = "Can't see where the robot is";
        }
        else
        {
            // Where the robot must go, seen from the robot.
            TrcPose2d move = startPose.relativeTo(averagePose);
            double turn = TrcUtil.normalizeAngle(startPose.angle - averagePose.angle);
            double distance = Math.hypot(move.x, move.y);

            if (distance <= positionTolerance && Math.abs(turn) <= headingTolerance)
            {
                text = String.format(Locale.US, "OK, %.1f in and %.1f deg off", distance, Math.abs(turn));
            }
            else
            {
                StringBuilder steps = new StringBuilder();

                // At least one of them must be shown, also if the tolerances are very small.
                double minMove = Math.min(MIN_MOVE, positionTolerance/2.0);
                double minTurn = Math.min(MIN_TURN, headingTolerance);
                addStep(steps, move.x, minMove, "Move", "in forward", "in back");
                addStep(steps, move.y, minMove, "Move", "in left", "in right");
                addStep(steps, turn, minTurn, "Turn", "deg left", "deg right");
                text = distance > maxDistance? "Wrong auto or alliance? " + steps: steps.toString();
            }
        }

        return text;
    }   //check

    /**
     * This method adds a new pose to the average.
     *
     * @param robotPose specifies the measured field pose, null if there is none.
     */
    private void updateAverage(TrcPose2d robotPose)
    {
        if (robotPose == null ||
            !Double.isFinite(robotPose.x) || !Double.isFinite(robotPose.y) || !Double.isFinite(robotPose.angle))
        {
            averagePose = null;
        }
        else if (
            averagePose == null || averagePose.distanceTo(robotPose) > MAX_JITTER_DISTANCE ||
            Math.abs(TrcUtil.normalizeAngle(robotPose.angle - averagePose.angle)) > MAX_JITTER_TURN)
        {
            averagePose = robotPose.clone();
        }
        else
        {
            averagePose.x += NEW_POSE_WEIGHT*(robotPose.x - averagePose.x);
            averagePose.y += NEW_POSE_WEIGHT*(robotPose.y - averagePose.y);
            averagePose.angle += NEW_POSE_WEIGHT*TrcUtil.normalizeAngle(robotPose.angle - averagePose.angle);
        }
    }   //updateAverage

    /**
     * This method adds one correction to the text if it is large enough.
     *
     * @param steps specifies the text.
     * @param amount specifies how much to move or turn.
     * @param minAmount specifies the smallest amount that is mentioned.
     * @param verb specifies what to do.
     * @param positive specifies the unit and direction of a positive amount.
     * @param negative specifies the unit and direction of a negative amount.
     */
    private static void addStep(
        StringBuilder steps, double amount, double minAmount, String verb, String positive, String negative)
    {
        if (Math.abs(amount) >= minAmount)
        {
            if (steps.length() > 0) steps.append(", ");
            steps.append(
                String.format(Locale.US, "%s %.1f %s", verb, Math.abs(amount), amount > 0.0? positive: negative));
        }
    }   //addStep

}   //class StartPoseCheck
