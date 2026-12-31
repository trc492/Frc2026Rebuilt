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

import java.util.List;

import org.wpilib.math.trajectory.HolonomicTrajectory;

import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.timer.TrcTimer;

/**
 * This class implements a command that drives one trajectory. The caller sets it with setTrajectory, then calls start.
 */
public class CmdTrajectoryDrive extends TrcCommand
{
    private final TrajectoryDrive trajectoryDrive;
    private final TrcEvent event;
    private final TrcTimer delayTimer;
    private final TrcEvent delayEvent;
    private HolonomicTrajectory trajectory = null;
    private List<TrajectoryDrive.Marker> markers = null;
    private double startDelay = 0.0;
    private double timeout = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name.
     * @param trajectoryDrive specifies the object that drives the trajectory.
     */
    public CmdTrajectoryDrive(String instanceName, TrajectoryDrive trajectoryDrive)
    {
        super(instanceName);
        this.trajectoryDrive = trajectoryDrive;
        event = new TrcEvent(instanceName);
        delayTimer = new TrcTimer(instanceName + ".delay");
        delayEvent = new TrcEvent(instanceName + ".delay");
    }   //CmdTrajectoryDrive

    /**
     * This method sets the trajectory for start to drive.
     *
     * @param trajectory specifies the trajectory with field poses, in the units of WPILib.
     * @param markers specifies the markers sorted by time, can be null if there are none.
     * @param startDelay specifies the time to wait before driving in seconds, 0.0 for none.
     * @param timeout specifies the maximum time of the drive in seconds, 0.0 for no timeout.
     */
    public void setTrajectory(
        HolonomicTrajectory trajectory, List<TrajectoryDrive.Marker> markers, double startDelay, double timeout)
    {
        this.trajectory = trajectory;
        this.markers = markers;
        this.startDelay = startDelay;
        this.timeout = timeout;
    }   //setTrajectory

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to start the delay before the drive.
     *
     * @throws IllegalStateException if no trajectory was set.
     */
    @Override
    protected void startCommand()
    {
        if (trajectory == null)
        {
            throw new IllegalStateException(instanceName + ": setTrajectory must be called before start.");
        }

        event.clear();
        delayEvent.clear();
        if (startDelay > 0.0)
        {
            delayTimer.set(startDelay, delayEvent);
        }
        else
        {
            delayEvent.signal();
        }
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        delayTimer.cancel();
        trajectoryDrive.cancel(null);
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to start the drive after the delay, and to check if
     * it is done.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the drive is done (at the end, timed out or canceled), false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        if (delayEvent.isSignaled())
        {
            delayEvent.clear();
            trajectoryDrive.start(null, trajectory, markers, event, timeout);
        }

        return event.isSignaled() || event.isCanceled();
    }   //runCmdTask

}   //class CmdTrajectoryDrive
