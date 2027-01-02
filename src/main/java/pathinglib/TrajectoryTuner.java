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

import org.wpilib.math.trajectory.HolonomicTrajectory;
import org.wpilib.math.trajectory.TrapezoidProfile;

import java.util.List;
import java.util.Locale;

import trclib.drivebase.TrcDriveBase;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;

/**
 * This class tunes the gains of a TrajectoryDrive. It drives back and forth on one axis and measures how well the robot
 * follows. THE ROBOT MOVES with the speed of a real path, so it must have room.
 * <p>
 * It adds tune items (see TrcSubsystem), the instance name plus a suffix, e.g. "TrajectoryDrive.X":
 * <ul>
 *   <li>".X" and ".Y" drive forward and left. Both tune the same position gain.</li>
 *   <li>".Turn" turns in place and tunes the heading gain.</li>
 * </ul>
 * Loading an item makes the robot pose the origin. GoToTarget and NextTargetUp drive to the tune target in inches or
 * degrees, NextTargetDown drives back to the origin. Kp is the gain. Ka is the acceleration time of X and Y. The other
 * gains aren't used. The new gains are used for all paths until the robot program restarts, so copy good ones to the
 * robot code.
 */
public class TrajectoryTuner extends TrcSubsystem<TrcSubsystem.NoAction, TrcSubsystem.NoAction>
{
    /**
     * This enum is what the robot does in a tune move, seen from the robot at the origin.
     */
    private enum Axis
    {
        // Drive forward and backward.
        X,
        // Drive left and right.
        Y,
        // Turn in place.
        TURN
    }   //enum Axis

    // With bad gains the robot may never get within the tolerance.
    private static final double EXTRA_TIME = 2.0;           // in seconds
    private static final double DEF_DISTANCE = 60.0;        // in inches
    private static final double DEF_TURN = 90.0;            // in degrees

    private final TrcDbgTrace tracer = new TrcDbgTrace();
    private final TrcDriveBase driveBase;
    private final TrajectoryDrive trajectoryDrive;
    private final TrapezoidProfile.Constraints limits, turnLimits;
    private TrcPose2d origin = new TrcPose2d();
    // The move that is being driven, null if none.
    private TrcEvent moveEvent = null;
    private boolean moved = false;
    private Axis axis = Axis.X;
    private double plannedTime = 0.0;
    private double startTime = 0.0;
    private String result = "Ready";

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param instanceName specifies the instance name. The names of the tune items start with it, and it is the owner
     *        of the drive base during a move.
     * @param driveBase specifies the drive base.
     * @param trajectoryDrive specifies the object to tune.
     * @param maxVelocity specifies the highest velocity of a move in inches per second.
     * @param maxAcceleration specifies its acceleration in inches per second squared.
     * @param maxTurnVelocity specifies the highest turn rate of a move in degrees per second.
     * @param maxTurnAcceleration specifies its turn acceleration in degrees per second squared.
     */
    public TrajectoryTuner(
        String instanceName, TrcDriveBase driveBase, TrajectoryDrive trajectoryDrive, double maxVelocity,
        double maxAcceleration, double maxTurnVelocity, double maxTurnAcceleration)
    {
        super(instanceName, false, NoAction.class, NoAction.class);
        if (!(maxVelocity > 0.0 && maxAcceleration > 0.0 && maxTurnVelocity > 0.0 && maxTurnAcceleration > 0.0))
        {
            throw new IllegalArgumentException(instanceName + ": the limits of the moves must be positive.");
        }

        this.driveBase = driveBase;
        this.trajectoryDrive = trajectoryDrive;
        limits = new TrapezoidProfile.Constraints(maxVelocity, maxAcceleration);
        turnLimits = new TrapezoidProfile.Constraints(maxTurnVelocity, maxTurnAcceleration);
    }   //TrajectoryTuner

    /**
     * This method finds the axis of a tune item.
     *
     * @param tuneItemName specifies the name of the tune item, can be null.
     * @return axis, null if it is the tune item of somebody else.
     */
    private Axis getAxis(String tuneItemName)
    {
        Axis tuneAxis = null;

        for (Axis value: Axis.values())
        {
            if ((instanceName + "." + value).equalsIgnoreCase(tuneItemName)) tuneAxis = value;
        }

        return tuneAxis;
    }   //getAxis

    /**
     * This method starts a move and returns right away. It replaces a move that isn't done yet.
     *
     * @param axis specifies what to do.
     * @param goal specifies where to go, seen from the origin: inches forward or left, or degrees counterclockwise. The
     *        robot turns the short way.
     */
    private void start(Axis axis, double goal)
    {
        TrcPose2d robotVelocity = driveBase.getFieldVelocity();

        stop();
        if (!Double.isFinite(goal))
        {
            result = "The target is invalid";
        }
        else if (!driveBase.acquireExclusiveAccess(instanceName))
        {
            result = "Somebody else is using the drive base";
        }
        else
        {
            TrcPose2d move = new TrcPose2d(
                axis == Axis.X? goal: 0.0, axis == Axis.Y? goal: 0.0, axis == Axis.TURN? goal: 0.0);
            TrcPose2d startOffset = axis == Axis.TURN? new TrcPose2d(): new TrcPose2d(-move.x, -move.y, 0.0);
            HolonomicTrajectory trajectory =
                new Approach(origin.addRelativePose(move), startOffset, limits, turnLimits).createTrajectory(
                    driveBase.getFieldPosition(), robotVelocity);

            this.axis = axis;
            plannedTime = trajectory.duration();
            startTime = TrcTimer.getCurrentTime();
            result = "Driving to " + goal;
            moved = true;
            moveEvent = new TrcEvent(instanceName);
            moveEvent.setCallback(this::moveDone, moveEvent);
            trajectoryDrive.start(instanceName, trajectory, List.of(), moveEvent, plannedTime + EXTRA_TIME);
        }
        tracer.traceInfo(instanceName, axis + ": " + result);
    }   //start

    /**
     * This method stops the move, if there is one. Any button of the driver should call it while tuning.
     *
     * @return true if the robot was moving, false otherwise.
     */
    public boolean stop()
    {
        boolean moving = moveEvent != null;

        if (moving)
        {
            moveEvent = null;
            trajectoryDrive.cancel(instanceName);
            driveBase.releaseExclusiveAccess(instanceName);
            result = "Stopped";
        }

        return moving;
    }   //stop

    /**
     * This method is called when a move is done. It shows how well the robot followed.
     *
     * @param context specifies the event of the move.
     * @param canceled specifies true if the robot got too far away, false if it is done or has timed out.
     */
    private void moveDone(Object context, boolean canceled)
    {
        // Not the current move anymore if it was stopped or replaced.
        if (context == moveEvent)
        {
            boolean isTurn = axis == Axis.TURN;
            double lateTime = TrcTimer.getCurrentTime() - startTime - plannedTime;

            moveEvent = null;
            driveBase.releaseExclusiveAccess(instanceName);
            result = String.format(
                Locale.US, "%s: at most %.1f %s off, %.2f at the end, %.2f s late",
                canceled? "TOO FAR OFF": lateTime >= EXTRA_TIME? "NOT IN TOLERANCE": "Done",
                isTurn? trajectoryDrive.getLargestHeadingError(): trajectoryDrive.getLargestPositionError(),
                isTurn? "deg": "in",
                isTurn? trajectoryDrive.getHeadingError(): trajectoryDrive.getPositionError(), lateTime);
            tracer.traceInfo(instanceName, axis + ": " + result);
        }
    }   //moveDone

    /**
     * This method shows what the robot is doing, or how well it followed in the last move, if one of the tune items is
     * selected. Call it on every slow loop while tuning.
     *
     * @param lineNum specifies the first dashboard line to use.
     * @return next available dashboard line.
     */
    public int displayTuneStatus(int lineNum)
    {
        if (getAxis(getTuneItemName()) != null)
        {
            dashboard.displayPrintf(lineNum++, "%s: %s", getTuneItemName(), result);
        }

        return lineNum;
    }   //displayTuneStatus

    /**
     * This method returns the part of a field pose that belongs to an axis.
     *
     * @param axis specifies the axis.
     * @param pose specifies the field pose.
     * @return position seen from the origin in inches or degrees.
     */
    private double getValue(Axis axis, TrcPose2d pose)
    {
        TrcPose2d relativePose = pose.relativeTo(origin);

        return axis == Axis.X? relativePose.x:
               axis == Axis.Y? relativePose.y: Math.IEEEremainder(pose.angle - origin.angle, 360.0);
    }   //getValue

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method stops the robot if it is driving for a tune item.
     */
    @Override
    public void cancel()
    {
        stop();
    }   //cancel

    /**
     * This method does nothing, there is nothing to calibrate.
     *
     * @param owner not used.
     * @param completionEvent not used.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
    }   //zeroCalibrate

    /**
     * This method does nothing, there is no state to reset.
     */
    @Override
    public void resetState()
    {
    }   //resetState

    /**
     * This method does nothing, there are no button actions.
     *
     * @param action not used.
     * @param pressed not used.
     */
    @Override
    public void subsystemAction(NoAction action, boolean pressed)
    {
    }   //subsystemAction

    /**
     * This method does nothing, there are no analog actions.
     *
     * @param action not used.
     * @param inputs not used.
     */
    @Override
    public void subsystemControl(NoAction action, double... inputs)
    {
    }   //subsystemControl

    /**
     * This method moves a tune item.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        Axis tuneAxis = getAxis(tuneItemName);

        if (tuneAxis != null)
        {
            if (action == TuneAction.Stop)
            {
                stop();
            }
            else
            {
                start(tuneAxis, action == TuneAction.NextTargetDown? 0.0: getTuneTarget());
            }
        }
    }   //tuneSubsystem

    /**
     * This method does nothing, the tune parameters are published by TrcSubsystem.
     */
    @Override
    public void publishToDashboard()
    {
    }   //publishToDashboard

    /**
     * This method shows nothing, see displayTuneStatus.
     *
     * @param lineNum specifies the first dashboard line to use.
     * @param slowLoop not used.
     * @return same dashboard line.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        return lineNum;
    }   //updateStatus

    /**
     * This method does nothing, TrajectoryDrive logs its errors.
     *
     * @param slowLoop not used.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
    }   //updateDataLog

    /**
     * This method shows the parameters of a tune item on the dashboard. The current robot pose becomes the origin of the
     * moves. Loading the item of another subsystem stops the robot too.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        Axis tuneAxis = getAxis(tuneItemName);

        stop();
        if (tuneAxis != null)
        {
            boolean isTurn = tuneAxis == Axis.TURN;

            origin = driveBase.getFieldPosition();
            moved = false;
            result = "Ready";
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        isTurn? trajectoryDrive.getHeadingKp(): trajectoryDrive.getPositionKp(), 0.0, 0.0, 0.0, 0.0)
                    .setFFCoefficients(0.0, 0.0, isTurn? 0.0: trajectoryDrive.getAccelerationTime())
                    .setPidControlParams(
                        isTurn? trajectoryDrive.getHeadingTolerance(): trajectoryDrive.getPositionTolerance(), true),
                isTurn? DEF_TURN: DEF_DISTANCE, () -> getValue(tuneAxis, driveBase.getFieldPosition()),
                // Before the first move, the last target of TrajectoryDrive has nothing to do with the tuning.
                () -> moved? getValue(tuneAxis, trajectoryDrive.getTargetPose()): 0.0);
        }
    }   //updateParamsToDashboard

    /**
     * This method applies the tune parameters on the dashboard to a tune item. Invalid ones change nothing.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        Axis tuneAxis = getAxis(tuneItemName);

        if (tuneAxis != null)
        {
            TrcMotor.PidParams pidParams = getTuneParams();
            boolean valid = tuneAxis == Axis.TURN?
                trajectoryDrive.tuneHeading(pidParams.pidCoeffs.kP, pidParams.pidTolerance):
                trajectoryDrive.tunePosition(
                    pidParams.pidCoeffs.kP, pidParams.ffCoeffs.kA, pidParams.pidTolerance);

            if (!valid)
            {
                tracer.traceWarn(
                    instanceName, tuneItemName + ": Kp and tolerance must be positive, nothing changed.");
            }
        }
    }   //updateParamsFromDashboard

}   //class TrajectoryTuner
