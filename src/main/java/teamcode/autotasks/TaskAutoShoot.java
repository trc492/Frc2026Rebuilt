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

package teamcode.autotasks;

import teamcode.Robot;
import teamcode.subsystems.Shooter;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcOwnershipMgr;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements auto-assist task.
 */
public class TaskAutoShoot extends TrcAutoTask<TaskAutoShoot.State>
{
    private static final String moduleName = TaskAutoShoot.class.getSimpleName();

    public enum State
    {
        START,
        SHOOT,
        DONE
    }   //enum State

    private static class TaskParams
    {
        public boolean autoStop = false;
        public boolean noPassback = false;
        public boolean noWait = false;

        public TaskParams(boolean autoStop, boolean noPassback, boolean noWait)
        {
            this.autoStop = autoStop;
            this.noPassback = noPassback;
            this.noWait = noWait;
        }   //TaskParams

        public String toString()
        {
            return "(autoStop=" + autoStop + ", noPassback=" + noPassback + ", noWait=" + noWait + ")";
        }   //toString
    }   //class TaskParams

    private final Robot robot;
    private final TrcEvent leftShooterReadyEvent;
    private final TrcEvent rightShooterReadyEvent;
    private final TrcEvent turretReadyEvent;
    private final TrcEvent leftShooterDone;
    private final TrcEvent rightShooterDone;

    private TaskParams taskParams = null;
    private double shootReadyTimeout = 0.0;
    private boolean turretReady = false;
    private boolean leftShooterShooting = false;
    private boolean rightShooterShooting = false;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object that contains all the necessary subsystems.
     */
    public TaskAutoShoot(Robot robot)
    {
        super(moduleName, TrcTaskMgr.TaskType.POST_PERIODIC_TASK);
        this.robot = robot;
        this.leftShooterReadyEvent = new TrcEvent(moduleName + ".leftShooterReady");
        this.rightShooterReadyEvent = new TrcEvent(moduleName + ".rightShooterReady");
        this.turretReadyEvent = new TrcEvent(moduleName + ".turretReady");
        this.leftShooterDone = new TrcEvent(moduleName + ".leftShooterDone");
        this.rightShooterDone = new TrcEvent(moduleName + ".rightShooterDone");
    }   //TaskAutoShoot

    /**
     * This method starts the auto-assist operation.
     *
     * @param owner specifies the owner to acquire subsystem ownerships, can be null if not requiring ownership.
     * @param completionEvent specifies the event to signal when done, can be null if none provided.
     * @param autoStop specifies true to detect hopper empty and auto stop, false otherwise.
     * @param noPassback specifies true to force shooters to tracking AllianceHub only.
     * @param noWait specifies true to not wait for the shooter ready, false otherwise.
     */
    public void autoShoot(String owner, TrcEvent completionEvent, boolean autoStop, boolean noPassback, boolean noWait)
    {
        taskParams = new TaskParams(autoStop, noPassback, noWait);
        tracer.traceInfo(
            moduleName,
            "autoShoot(owner=" + owner + ", event=" + completionEvent + ", taskParams=" + taskParams + ")");
        robot.shooterSubsystem.enableGoalTracking(true, true, true, noPassback);
        startAutoTask(owner, State.START, completionEvent);
    }   //autoShoot

    //
    // Implement TrcAutoTask abstract methods.
    //

    /**
     * This method is called to acquire ownership of all subsystems involved in the auto task operation. This is
     * typically called before starting an auto task operation.
     *
     * @param owner specifies the owner to acquire the subsystem ownerships.
     * @return true if acquired all subsystems ownership, false otherwise. It releases all ownership if any acquire
     *         failed.
     */
    @Override
    protected boolean acquireSubsystemsOwnership(String owner)
    {
        // Shooters and turret are controlled by GoalTracking, so don't take ownership here.
        // AutoShoot involves transfers and feeder, take their ownership here.
        return owner == null ||
               (robot.leftTransfer == null || robot.leftTransfer.acquireExclusiveAccess(owner)) &&
               (robot.rightTransfer == null || robot.rightTransfer.acquireExclusiveAccess(owner)) &&
               (robot.feeder == null || robot.feeder.acquireExclusiveAccess(owner));
    }   //acquireSubsystemsOwnership

    /**
     * This method is called to release ownership of all subsystems involved in the auto task operation. This is
     * typically called if the auto task operation is completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void releaseSubsystemsOwnership(String owner)
    {
        if (owner != null)
        {
            TrcOwnershipMgr ownershipMgr = TrcOwnershipMgr.getInstance();
            tracer.traceInfo(
                moduleName,
                "Releasing subsystem ownership on behalf of " + owner +
                "\nleftTransfer=" + ownershipMgr.getOwner(robot.leftTransfer) +
                "\nrightTransfer=" + ownershipMgr.getOwner(robot.rightTransfer) +
                "\nfeeder=" + ownershipMgr.getOwner(robot.feeder));
            if (robot.leftTransfer != null) robot.leftTransfer.releaseExclusiveAccess(owner);
            if (robot.rightTransfer != null) robot.rightTransfer.releaseExclusiveAccess(owner);
            if (robot.feeder != null) robot.feeder.releaseExclusiveAccess(owner);
        }
    }   //releaseSubsystemsOwnership

    /**
     * This method is called to stop all the subsystems. This is typically called if the auto task operation is
     * completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void stopSubsystems(String owner)
    {
        tracer.traceInfo(moduleName, "Stopping subsystems.");
        if (robot.leftTransfer != null) robot.leftTransfer.cancel();
        if (robot.rightTransfer != null) robot.rightTransfer.cancel();
        if (robot.feeder != null) robot.feeder.cancel();
        robot.shooterSubsystem.disableGoalTracking();
        robot.shooterSubsystem.cancel();
    }   //stopSubsystems

    /**
     * This methods is called periodically to run the auto-assist task.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param state specifies the current state of the task.
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false if running the fast loop on the main robot thread.
     */
    @Override
    protected void runTaskState(
        String owner, State state, TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        switch (state)
        {
            case START:
                if (robot.leftShooter != null)
                {
                    tracer.traceInfo(moduleName, "***** Wait for left Shooter ready.");
                    leftShooterReadyEvent.clear();
                    leftShooterShooting = false;
                    robot.leftShooter.monitorShooterReady(leftShooterReadyEvent, 0.0);
                }

                if (robot.rightShooter != null)
                {
                    tracer.traceInfo(moduleName, "***** Wait for right Shooter ready.");
                    rightShooterReadyEvent.clear();
                    rightShooterShooting = false;
                    robot.rightShooter.monitorShooterReady(rightShooterReadyEvent, 0.0);
                }

                if (robot.turret != null)
                {
                    tracer.traceInfo(moduleName, "***** Wait for Turret ready.");
                    turretReadyEvent.clear();
                    turretReady = false;
                    robot.shooterSubsystem.waitForTurretReady(turretReadyEvent, 0.0);
                }
                else
                {
                    turretReady = true;
                }

                shootReadyTimeout = TrcTimer.getCurrentTime() + Shooter.Params.SHOOTER_READY_TIMEOUT;
                // Go to SHOOT when any of them is ready.
                sm.waitForEvents(
                    State.SHOOT, false,
                    robot.leftShooter != null? leftShooterReadyEvent: null,
                    robot.rightShooter != null? rightShooterReadyEvent: null,
                    robot.turret != null? turretReadyEvent: null);
                break;

            case SHOOT:
                boolean timedOut = TrcTimer.getCurrentTime() > shootReadyTimeout;
                if (taskParams.noWait || !turretReady && (robot.turret == null || turretReadyEvent.isSignaled()))
                {
                    turretReady = true;
                }

                if (robot.leftShooter != null && !leftShooterShooting &&
                    (taskParams.noWait || timedOut || turretReady && leftShooterReadyEvent.isSignaled()))
                {
                    tracer.traceInfo(
                        moduleName,
                        "***** Start left shooter shooting (timedout=%s, turretReady=%s).", timedOut, turretReady);
                    leftShooterDone.clear();
                    robot.shooterSubsystem.leftShoot(owner, leftShooterDone, taskParams.autoStop);
                    leftShooterShooting = true;
                }

                if (robot.rightShooter != null && !rightShooterShooting &&
                    (taskParams.noWait || timedOut || turretReady && rightShooterReadyEvent.isSignaled()))
                {
                    tracer.traceInfo(
                        moduleName,
                        "***** Start right shooter shooting (timedout=%s, turretReady=%s).", timedOut, turretReady);
                    rightShooterDone.clear();
                    robot.shooterSubsystem.rightShoot(owner, rightShooterDone, taskParams.autoStop);
                    rightShooterShooting = true;
                }
                // If autoStop is false, leftShooterDone and rightShooterDone will never signal.
                // In this case, TaskAutoShoot will "hang" forever in SHOOT state. This is intentional.
                // This is intended to allow Operator in TeleOp to control when the shooter will stop becasue
                // we don't want the shooter to stop just because the feeder didn't deliver balls fast enough
                // that triggers the velTrigger timeout. In TeleOp, the operator can press AutoShoot cancel button
                // to cacnel the AutoTask.
                if ((robot.leftShooter == null || leftShooterShooting) &&
                    (robot.rightShooter == null || rightShooterShooting))
                {
                    // Wait for both shooters done.
                    sm.waitForEvents(
                        State.DONE, true,
                        robot.leftShooter != null? leftShooterDone: null,
                        robot.rightShooter != null? rightShooterDone: null);
                }
                break;

            case DONE:
            default:
                // Stop task.
                stopAutoTask(true);
                break;
        }
    }   //runTaskState
 
}   //class TaskAutoShoot
