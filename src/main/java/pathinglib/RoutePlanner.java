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

import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;

import java.util.List;

import trclib.pathdrive.TrcPose2d;

/**
 * This interface finds a way to a target while the robot is running. PathingMgr only knows this interface, so the
 * library that does the search can be replaced. The methods are called on the main robot thread and must not block.
 */
public interface RoutePlanner
{
    /**
     * This enum is the state of the search that was started last.
     */
    enum Status
    {
        SEARCHING,
        FOUND,
        NO_ROUTE,
        INVALID_TARGET
    }   //enum Status

    /**
     * This method starts a search and returns right away. It replaces a search that is still running.
     *
     * @param startPose specifies the field pose where the route starts in inches and degrees.
     * @param startVelocity specifies the X and Y velocity there in field directions in inches per second. Its angle is
     *        not used. The route starts with the part of it that goes in its direction.
     * @param targetPose specifies the field pose where the robot must stop in inches and degrees.
     */
    void startSearch(TrcPose2d startPose, TrcPose2d startVelocity, TrcPose2d targetPose);

    /**
     * This method returns the state of the search.
     *
     * @return state of the search that was started last.
     */
    Status getStatus();

    /**
     * This method returns the route that was found.
     *
     * @return route with field poses in the units of WPILib, null if the status is not FOUND.
     */
    HolonomicTrajectory getRoute();

    /**
     * This method checks if the robot can drive samples without going into an obstacle. It is called on another
     * thread than the other methods.
     *
     * @param samples specifies the samples with field poses in the units of WPILib.
     * @return true if they are free, false otherwise. They may start in an obstacle and leave it.
     */
    boolean isFree(List<HolonomicSample> samples);

}   //interface RoutePlanner
