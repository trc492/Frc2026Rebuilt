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

import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcEvent;

/**
 * This class lines the robot up with a target for the driver in TeleOp. Call start when a button is pressed, cancel when
 * it is released, and updateSticks with the sticks in every loop. The driver gets the control back when the robot is
 * there, when the button is released or when the sticks are moved again.
 */
public class DriverAlign
{
    private final TrcDriveBase driveBase;
    private final PathingMgr pathingMgr;
    // Ends with our request. PathingMgr may be driving for somebody else after that.
    private TrcEvent event = null;
    private boolean sticksReleased = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param driveBase specifies the drive base.
     * @param pathingMgr specifies the object that drives.
     */
    public DriverAlign(TrcDriveBase driveBase, PathingMgr pathingMgr)
    {
        this.driveBase = driveBase;
        this.pathingMgr = pathingMgr;
    }   //DriverAlign

    /**
     * This method starts to line up with the closest target and returns right away.
     *
     * @param approachOffset specifies where the straight part starts, seen from the robot at the target (see
     *        PathingMgr.alignToPose).
     * @param timeout specifies the maximum time in seconds, 0.0 for no timeout.
     * @param targetPoses specifies the field poses to choose from in inches and degrees, already for our alliance.
     * @return true if it was started, false if it was rejected (see PathingMgr.getResult).
     */
    public boolean start(TrcPose2d approachOffset, double timeout, TrcPose2d... targetPoses)
    {
        TrcPose2d robotPose = driveBase.getFieldPosition(), closestPose = null;

        for (TrcPose2d targetPose: targetPoses)
        {
            if (closestPose == null || robotPose.distanceTo(targetPose) < robotPose.distanceTo(closestPose))
            {
                closestPose = targetPose;
            }
        }
        sticksReleased = false;
        event = new TrcEvent("DriverAlign");

        return pathingMgr.alignToPose(null, closestPose, approachOffset, event, timeout);
    }   //start

    /**
     * This method checks if the robot is lining up.
     *
     * @return true if it is, false if it is done or was never started.
     */
    public boolean isActive()
    {
        return event != null && !event.isSignaled() && !event.isCanceled();
    }   //isActive

    /**
     * This method ends what start is doing, so that the driver can drive again. It does nothing if it isn't active.
     */
    public void cancel()
    {
        if (isActive()) pathingMgr.cancel();
    }   //cancel

    /**
     * This method gives the control back to a driver who moves the sticks. They may still be moved from before when it
     * starts, so they must have been released once.
     *
     * @param inputs specifies the values of the sticks, 0.0 if they aren't moved.
     */
    public void updateSticks(double... inputs)
    {
        if (isActive())
        {
            boolean moved = false;

            for (double input: inputs) moved |= input != 0.0;
            if (!moved)
            {
                sticksReleased = true;
            }
            else if (sticksReleased)
            {
                cancel();
            }
        }
    }   //updateSticks

}   //class DriverAlign
