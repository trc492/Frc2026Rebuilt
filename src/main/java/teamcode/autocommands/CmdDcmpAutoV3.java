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

package teamcode.autocommands;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

import java.util.Arrays;
import java.util.function.IntConsumer;

import teamcode.FrcAuto.AutoChoices;
import teamcode.FrcAuto.AutoStartPos;
import teamcode.FrcAuto.Type;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.autotasks.TaskAutoClimb.ClimbSide;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcCoroutine;
import trclib.robotcore.TrcEvent;

/**
 * This class implements the autonomous strategy of CmdDcmpAuto as a WPILib Commands v3 command, so the two can be
 * compared. It does the same, and it shows how Commands v3 and our state machines work together:
 * <ul>
 *   <li>Each of the two routes is a method with the steps in the order in which they happen. Each await is what a state
 *       is in CmdDcmpAuto.</li>
 *   <li>Steps that happen more than once (follow a path, shoot) are methods with parameters.</li>
 *   <li>Shooting is TaskAutoShootV3, a v3 command. A timeout also stops it, so no state has to remember that.</li>
 *   <li>Climbing is TaskAutoClimb, a state machine. TeleOp uses it too.</li>
 * </ul>
 * Steps whose subsystem the robot doesn't have are skipped.
 */
public class CmdDcmpAutoV3
{
    private static final String moduleName = CmdDcmpAutoV3.class.getSimpleName();
    // A robot that is blocked never gets to the end of its path. Normally, no path takes that long.
    private static final double DRIVE_TIMEOUT = 8.0;            // in seconds
    private static final double FIRST_SHOOT_TIMEOUT = 4.5;      // in seconds
    private static final double DEPOT_SHOOT_TIMEOUT = 15.0;     // in seconds
    // Leaves enough time to climb.
    private static final double CLIMB_SHOOT_TIMEOUT = 7.0;      // in seconds

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcEvent driveEvent;
    private final TrcEvent climbEvent;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdDcmpAutoV3(Robot robot, AutoChoices autoChoices)
    {
        this.robot = robot;
        this.autoChoices = autoChoices;
        driveEvent = new TrcEvent(moduleName + ".driveEvent");
        climbEvent = new TrcEvent(moduleName + ".climbEvent");
    }   //CmdDcmpAutoV3

    /**
     * This method creates the autonomous command. It can be run again.
     *
     * @return created command.
     */
    public Command createCommand()
    {
        return Command.noRequirements(this::run).whenExited(this::stop).named(moduleName);
    }   //createCommand

    /**
     * This method is the autonomous. Every await and wait pauses it here, and the rest of the robot keeps running.
     *
     * @param co specifies the coroutine of the command.
     */
    private void run(Coroutine co)
    {
        traceStep("Start");
        robot.setRobotStartPosition(autoChoices);
        if (robot.shooterSubsystem != null)
        {
            if (Shooter.Params.TURRET_HAS_ABS_ENC)
            {
                robot.zeroCalibrate(null, null);
            }
            else
            {
                // It goes on in the background while the autonomous continues.
                co.fork(zeroCalibrateAndAim());
            }
        }
        co.wait(Seconds.of(autoChoices.startDelay));

        if (autoChoices.autoType == Type.CENTER)
        {
            runDepotRoute(co);
        }
        else
        {
            runSweepRoute(co);
        }
        traceStep("Done");
    }   //run

    /**
     * This method is called when the command ends in any way, done or canceled. The paths and TaskAutoShootV3 clean up
     * after themselves.
     */
    private void stop()
    {
        if (robot.autoClimbTask != null)
        {
            // It does nothing if it is done already.
            robot.autoClimbTask.cancel();
        }

        if (robot.shooterSubsystem != null)
        {
            robot.shooterSubsystem.disableGoalTracking();
        }
    }   //stop

    /**
     * This method picks up fuel in the neutral zone, scores it, picks up fuel behind the hub and scores that too.
     *
     * @param co specifies the coroutine of the command.
     */
    private void runSweepRoute(Coroutine co)
    {
        boolean atDepot = autoChoices.startPos == AutoStartPos.START_POS_DEPOT;
        boolean isTrench = autoChoices.autoType == Type.TRENCH;
        TrcPose2d[] neutralZonePath = atDepot?
            RobotParams.Game.blueDoubleSweepDepotShallowPath: RobotParams.Game.blueDoubleSweepOutpostShallowPath;
        TrcPose2d[] sweepPath = isTrench?
            (atDepot?
                RobotParams.Game.blueDoubleSweepDepotTrenchPath: RobotParams.Game.blueDoubleSweepOutpostTrenchPath):
            (atDepot?
                RobotParams.Game.blueDoubleSweepDepotBumpPath: RobotParams.Game.blueDoubleSweepOutpostBumpPath);
        // These paths contain two sweeps. The second one starts at index 5.
        TrcPose2d[] hubPath = Arrays.copyOfRange(sweepPath, 5, 13);

        traceStep("Sweep the neutral zone");
        setIntakeEnabled(true);
        co.await(
            followPath(
                createPath(addExitPoint(neutralZonePath)).setOutputLimits(1.0, null),
                index ->
                {
                    switch (index)
                    {
                        case 1 -> trackGoalWithTurret();
                        case 2 -> setDriveLimits(0.7, null);
                        case 3 -> setDriveLimits(0.8, null);
                        case 4 -> setDriveLimits(1.0, 1.0);
                        // Don't slow down for the exit point.
                        case 7 -> robot.robotBase.purePursuitDrive.cancel();
                    }
                }));

        traceStep("Score");
        setIntakeEnabled(true);
        shoot(co, FIRST_SHOOT_TIMEOUT);

        traceStep("Sweep behind the hub");
        co.await(
            followPath(
                createPath(addExitPoint(hubPath)).setOutputLimits(0.8, 0.85),
                index ->
                {
                    switch (index)
                    {
                        case 1 -> trackGoalWithTurret();
                        case 5 -> { if (!isTrench) setDriveLimits(1.0, null); }
                        case 8 -> robot.robotBase.purePursuitDrive.cancel();
                    }
                }));

        traceStep("Score until the end");
        setIntakeEnabled(true);
        shoot(co, 0.0);
    }   //runSweepRoute

    /**
     * This method picks up the fuel of the depot and scores it, then it climbs if this is chosen.
     *
     * @param co specifies the coroutine of the command.
     */
    private void runDepotRoute(Coroutine co)
    {
        TrcPose2d depotPose = RobotParams.Game.BLUE_DEPOT_PICKUP_POSE;
        TrcPose2d endPose = depotPose.clone();
        endPose.x -= 35.0;

        traceStep("Pick up at the depot");
        setIntakeEnabled(true);
        trackGoalWithTurret();
        co.await(
            followPath(
                createPath(depotPose, endPose).setOutputLimits(0.5, null),
                index ->
                {
                    if (index == 1) setDriveLimits(0.8, null);
                }));

        traceStep("Score");
        shoot(co, autoChoices.doClimb? CLIMB_SHOOT_TIMEOUT: DEPOT_SHOOT_TIMEOUT);

        if (autoChoices.doClimb)
        {
            traceStep("Go to the tower");
            setIntakeEnabled(false);
            co.await(
                followPath(
                    new TrcPurePursuitDrive.PathParams()
                        .setPath(true, new TrcPose2d(-25.0, 0.0, 0.0)).setOutputLimits(0.8, null),
                    null));

            if (robot.autoClimbTask != null)
            {
                traceStep("Climb");
                robot.autoClimbTask.autoClimb(null, climbEvent, autoChoices.alliance, ClimbSide.DEPOT, 0.0);
                TrcCoroutine.awaitEvent(co, climbEvent);
            }
        }
    }   //runDepotRoute

    //
    // Steps.
    //

    /**
     * This method creates a command that follows a path. If it is canceled, the robot stops.
     *
     * @param params specifies the path and its output limits.
     * @param atWaypoint specifies the method to call with the index of each waypoint when the robot gets there, can be
     *        null if not provided.
     * @return created command.
     */
    private Command followPath(TrcPurePursuitDrive.PathParams params, IntConsumer atWaypoint)
    {
        return Command.noRequirements(co ->
        {
            robot.robotBase.purePursuitDrive.start(
                params
                    .setCompletionEvent(driveEvent)
                    .setTimeout(DRIVE_TIMEOUT)
                    .setNoOscillation(true)
                    .setWaypointCallback((context, canceled) ->
                    {
                        int index = ((TrcPurePursuitDrive.WaypointContext) context).index;

                        robot.globalTracer.traceInfo(moduleName, "Waypoint " + index);
                        if (robot.visionLocalizer != null)
                        {
                            robot.visionLocalizer.setWaypointMode(index);
                        }

                        if (atWaypoint != null)
                        {
                            atWaypoint.accept(index);
                        }
                    }));
            TrcCoroutine.awaitEvent(co, driveEvent);
        }).whenExited(() -> robot.robotBase.purePursuitDrive.cancel()).named("FollowPath");
    }   //followPath

    /**
     * This method shoots until the hopper is empty or the timeout has expired.
     *
     * @param co specifies the coroutine of the command that calls this.
     * @param timeout specifies the timeout in seconds, 0.0 for no timeout.
     */
    private void shoot(Coroutine co, double timeout)
    {
        if (robot.autoShootTaskV3 != null)
        {
            Command shootCommand = robot.autoShootTaskV3.autoShoot(null, true, true, false);

            co.await(timeout > 0.0? shootCommand.withTimeout(Seconds.of(timeout)): shootCommand);
        }
    }   //shoot

    /**
     * This method creates a command that zero calibrates the robot and then aims the turret.
     *
     * @return created command.
     */
    private Command zeroCalibrateAndAim()
    {
        return Command.noRequirements(co ->
        {
            TrcEvent zeroCalEvent = new TrcEvent(moduleName + ".zeroCalEvent");

            robot.zeroCalibrate(null, zeroCalEvent);
            if (TrcCoroutine.awaitEvent(co, zeroCalEvent))
            {
                robot.shooterSubsystem.enableGoalTracking(true, false, true, true);
            }
        }).named("ZeroCalibrateAndAim");
    }   //zeroCalibrateAndAim

    //
    // Helpers.
    //

    /**
     * This method creates a path from poses of the blue alliance.
     *
     * @param bluePoses specifies the field poses for the blue alliance.
     * @return path for the chosen alliance.
     */
    private TrcPurePursuitDrive.PathParams createPath(TrcPose2d... bluePoses)
    {
        return new TrcPurePursuitDrive.PathParams()
            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, bluePoses));
    }   //createPath

    /**
     * This method adds a point 13 inches behind the end of the path. The path is canceled at its real end, so the robot
     * doesn't slow down before it gets there.
     *
     * @param path specifies the path.
     * @return path with one more point.
     */
    private TrcPose2d[] addExitPoint(TrcPose2d[] path)
    {
        TrcPose2d[] longerPath = Arrays.copyOf(path, path.length + 1);

        longerPath[path.length] = path[path.length - 1].clone();
        longerPath[path.length].x -= 13.0;

        return longerPath;
    }   //addExitPoint

    /**
     * This method changes the drive power limits of the path being followed.
     *
     * @param moveLimit specifies the limit for moving.
     * @param turnLimit specifies the limit for turning, null to leave it as it is.
     */
    private void setDriveLimits(Double moveLimit, Double turnLimit)
    {
        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(moveLimit, turnLimit);
    }   //setDriveLimits

    /**
     * This method turns the turret to the hub while the robot drives.
     */
    private void trackGoalWithTurret()
    {
        if (robot.shooterSubsystem != null)
        {
            robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
        }
    }   //trackGoalWithTurret

    /**
     * This method turns the intake on or off.
     *
     * @param enabled specifies true to turn it on, false to turn it off.
     */
    private void setIntakeEnabled(boolean enabled)
    {
        if (robot.intakeSubsystem != null)
        {
            if (enabled)
            {
                robot.intakeSubsystem.setIntakeEnabled(true, Intake.Params.INTAKE_AUTO_POWER);
            }
            else
            {
                robot.intakeSubsystem.setIntakeEnabled(false);
            }
        }
    }   //setIntakeEnabled

    /**
     * This method shows the step on the dashboard and in the trace log. A state machine has the name of its state for
     * that, but nothing tells where a v3 command is waiting.
     *
     * @param step specifies the step that starts now.
     */
    private void traceStep(String step)
    {
        robot.dashboard.displayPrintf(15, "Step: " + step);
        robot.globalTracer.traceInfo(
            moduleName, ">>>>> " + step + ", robotPose=" + robot.robotBase.driveBase.getFieldPosition());
    }   //traceStep

}   //class CmdDcmpAutoV3
