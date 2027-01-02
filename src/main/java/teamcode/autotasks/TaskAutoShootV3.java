/*
 * Copyright (c) 2027 Titan Robotics Club (http://www.titanrobotics.com)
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

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

import teamcode.Robot;
import teamcode.subsystems.Shooter;
import trclib.robotcore.TrcCoroutine;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcShooter;

/**
 * This class does the same as TaskAutoShoot, but written as a WPILib Commands v3 command instead of a state machine.
 * <p>
 * The robot has two shooters, and each one should shoot as soon as it is ready. TaskAutoShoot does both in one state
 * that runs in every loop, with flags to remember which shooter has started already. Here, each shooter has its own
 * small command (see shootWhenReady), and both run at the same time.
 * </p>
 */
public class TaskAutoShootV3
{
    private static final String moduleName = TaskAutoShootV3.class.getSimpleName();

    private final Robot robot;
    private final TrcEvent turretReadyEvent;
    private final TrcEvent leftShooterReadyEvent;
    private final TrcEvent rightShooterReadyEvent;
    private final TrcEvent leftShooterDoneEvent;
    private final TrcEvent rightShooterDoneEvent;
    // Other threads may call isActive and cancel.
    private volatile boolean active = false;
    private volatile boolean cancelRequested = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object that contains all the necessary subsystems.
     */
    public TaskAutoShootV3(Robot robot)
    {
        this.robot = robot;
        turretReadyEvent = new TrcEvent(moduleName + ".turretReady");
        leftShooterReadyEvent = new TrcEvent(moduleName + ".leftShooterReady");
        rightShooterReadyEvent = new TrcEvent(moduleName + ".rightShooterReady");
        leftShooterDoneEvent = new TrcEvent(moduleName + ".leftShooterDone");
        rightShooterDoneEvent = new TrcEvent(moduleName + ".rightShooterDone");
    }   //TaskAutoShootV3

    /**
     * This method creates a command that tracks the goal and shoots. It ends when both shooters are done.
     *
     * @param owner specifies the owner to acquire the transfers and the feeder, can be null if not requiring
     *        ownership. Commands v3 only keeps other v3 commands away from the shooter. Ownership also stops the
     *        operator and our auto tasks.
     * @param autoStop specifies true to stop when the hopper is empty, false to shoot until the command is canceled.
     * @param noPassback specifies true to force shooters to tracking AllianceHub only.
     * @param noWait specifies true to not wait for the shooter ready, false otherwise.
     * @return created command.
     */
    public Command autoShoot(String owner, boolean autoStop, boolean noPassback, boolean noWait)
    {
        return robot.shooterSubsystem.run(
            co -> run(co, owner, autoStop, noPassback, noWait))
            .until(() -> cancelRequested).whenExited(() -> stop(owner)).named(moduleName);
    }   //autoShoot

    /**
     * This method checks if the command is running.
     *
     * @return true if it is running, false otherwise.
     */
    public boolean isActive()
    {
        return active;
    }   //isActive

    /**
     * This method cancels the command if it is running. It stops the next time the scheduler runs. It may be called
     * by any thread, unlike the methods of the scheduler.
     */
    public void cancel()
    {
        cancelRequested = active;
    }   //cancel

    /**
     * This method is the command.
     *
     * @param co specifies the coroutine of the command.
     * @param owner specifies the owner to acquire the transfers and the feeder, can be null if not requiring ownership.
     * @param autoStop specifies true to stop when the hopper is empty, false to shoot until the command is canceled.
     * @param noPassback specifies true to force shooters to tracking AllianceHub only.
     * @param noWait specifies true to not wait for the shooter ready, false otherwise.
     */
    private void run(Coroutine co, String owner, boolean autoStop, boolean noPassback, boolean noWait)
    {
        if (!acquireOwnership(owner))
        {
            robot.globalTracer.traceWarn(moduleName, "The transfers or the feeder are used by somebody else.");
            releaseOwnership(owner);
            return;
        }

        active = true;
        robot.shooterSubsystem.enableGoalTracking(true, true, true, noPassback);
        turretReadyEvent.clear();
        if (robot.turret != null)
        {
            robot.shooterSubsystem.waitForTurretReady(turretReadyEvent, 0.0);
        }
        else
        {
            turretReadyEvent.signal();
        }

        List<Command> shooters = new ArrayList<>();
        if (robot.leftShooter != null)
        {
            shooters.add(
                shootWhenReady(
                    "LeftShooter", robot.leftShooter, leftShooterReadyEvent, leftShooterDoneEvent, noWait,
                    doneEvent -> robot.shooterSubsystem.leftShoot(owner, doneEvent, autoStop)));
        }

        if (robot.rightShooter != null)
        {
            shooters.add(
                shootWhenReady(
                    "RightShooter", robot.rightShooter, rightShooterReadyEvent, rightShooterDoneEvent, noWait,
                    doneEvent -> robot.shooterSubsystem.rightShoot(owner, doneEvent, autoStop)));
        }
        // Both at the same time.
        co.awaitAll(shooters);
    }   //run

    /**
     * This method creates a command that waits until one shooter and the turret are ready, and then shoots.
     *
     * @param name specifies the name of the shooter for the trace log.
     * @param shooter specifies the shooter.
     * @param readyEvent specifies the event that is signaled when the shooter is ready.
     * @param doneEvent specifies the event that is signaled when the shooter is done.
     * @param noWait specifies true to not wait for the shooter ready, false otherwise.
     * @param shoot specifies the method that starts shooting. It gets the event to signal when it is done.
     * @return created command.
     */
    private Command shootWhenReady(
        String name, TrcShooter shooter, TrcEvent readyEvent, TrcEvent doneEvent, boolean noWait,
        Consumer<TrcEvent> shoot)
    {
        return Command.noRequirements(co ->
        {
            if (!noWait)
            {
                shooter.monitorShooterReady(readyEvent, 0.0);
                // After the timeout, it shoots anyway. Both shooters wait for the turret, so nobody clears its event.
                co.waitUntil(
                    () -> turretReadyEvent.isSignaled() && readyEvent.isSignaled(),
                    Seconds.of(Shooter.Params.SHOOTER_READY_TIMEOUT));
            }
            robot.globalTracer.traceInfo(
                moduleName, "***** %s starts shooting (turretReady=%s, shooterReady=%s).",
                name, turretReadyEvent.isSignaled(), readyEvent.isSignaled());
            // The shooter doesn't clear the event. It is still canceled if the command was canceled the last time.
            doneEvent.clear();
            shoot.accept(doneEvent);
            TrcCoroutine.awaitEvent(co, doneEvent);
        }).named(moduleName + "." + name);
    }   //shootWhenReady

    /**
     * This method is called when the command ends in any way: done, timed out or canceled. This is the only place for
     * the clean up: after a cancel, nothing more of the command runs, not even a finally block.
     *
     * @param owner specifies the owner that acquired the transfers and the feeder, can be null if none.
     */
    private void stop(String owner)
    {
        if (active)
        {
            active = false;
            cancelRequested = false;
            robot.shooterSubsystem.disableGoalTracking();
            robot.shooterSubsystem.cancel();
            releaseOwnership(owner);
        }
    }   //stop

    /**
     * This method acquires the transfers and the feeder. The goal tracking controls the shooters and the turret, so
     * they are not acquired here.
     *
     * @param owner specifies the owner, can be null if not requiring ownership.
     * @return true if successful, false if somebody else has at least one of them.
     */
    private boolean acquireOwnership(String owner)
    {
        return owner == null ||
               (robot.leftTransfer == null || robot.leftTransfer.acquireExclusiveAccess(owner)) &&
               (robot.rightTransfer == null || robot.rightTransfer.acquireExclusiveAccess(owner)) &&
               (robot.feeder == null || robot.feeder.acquireExclusiveAccess(owner));
    }   //acquireOwnership

    /**
     * This method releases the transfers and the feeder.
     *
     * @param owner specifies the owner, can be null if none.
     */
    private void releaseOwnership(String owner)
    {
        if (owner != null)
        {
            if (robot.leftTransfer != null) robot.leftTransfer.releaseExclusiveAccess(owner);
            if (robot.rightTransfer != null) robot.rightTransfer.releaseExclusiveAccess(owner);
            if (robot.feeder != null) robot.feeder.releaseExclusiveAccess(owner);
        }
    }   //releaseOwnership

}   //class TaskAutoShootV3
