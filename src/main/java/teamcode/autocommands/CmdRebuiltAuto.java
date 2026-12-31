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

package teamcode.autocommands;

import teamcode.FrcAuto;
import teamcode.FrcAuto.AutoStartPos;
import teamcode.FrcAuto.MoveTo;
import teamcode.FrcAuto.PassBack;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.Intake.Params;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements an autonomous strategy.
 */
public class CmdRebuiltAuto extends TrcCommand
{
    private static final String moduleName = CmdRebuiltAuto.class.getSimpleName();

    private enum State
    {
        START,
        DELAY_DONE,
        PICKUP_DEPOT,
        PICKUP_OUTPOST,
        OUTPOST_DELAY,
        FINISH_PICKUP,
        SHOOT_FUEL,
        CREATE_NEUTRAL_ZONE_PATH,
        CYCLE_NEUTRAL_ZONE,
        RETURN_TO_SCORE_POS,
        SHOOT_DELAY,
        SHOOT_NEUTRAL_FUEL,
        GO_TO_CLIMB_POS,
        CLIMB,
        DONE
    }   //enum State

    private final Robot robot;
    private final FrcAuto.AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;

    private int currentNeutralZoneCycles = 0;
    boolean atDepot = false;
    private TrcPose2d startPose = null;
    private TrcPose2d intermediatePose = null;
    private TrcPose2d pickupPose = null;
    private TrcPose2d endPose = null;
    private TrcPose2d[] neutralZonePath = null;
    private TrcPose2d[] neutralZoneReturnPath = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdRebuiltAuto(Robot robot, FrcAuto.AutoChoices autoChoices)
    {
        super(moduleName);
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdRebuiltAuto

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop what it is doing.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        if (robot.shooterSubsystem != null)
        {
            robot.shooterSubsystem.disableGoalTracking();
        }
        sm.stop();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            robot.dashboard.displayPrintf(15, "State: disabled or waiting (nextState=" + sm.getNextState() + ")...");
        }
        else
        {
            State nextState;

            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
                    // Set robot location according to auto choices.
                    robot.setRobotStartPosition(autoChoices);

                    if (robot.shooterSubsystem != null)
                    {
                        if (Shooter.Params.TURRET_HAS_ABS_ENC)
                        {
                            // robot.shooterSubsystem.enableGoalTracking(true, false, true, true);
                            robot.zeroCalibrate(null, null);
                        }
                        else
                        {
                            TrcEvent callbackEvent = new TrcEvent(moduleName + ".goalTrackingCallbackEvent");
                            // Turn on AutoGoalTracking once the turret is zero calibrated.
                            callbackEvent.setCallback(
                                (ctxt, canceled) ->
                                {
                                    robot.globalTracer.traceInfo(
                                        moduleName, "***** Enable GoalTracking on turret only (canceled=%s).", canceled);
                                    if (!canceled)
                                    {
                                        robot.shooterSubsystem.enableGoalTracking(true, false, true, true);
                                    }
                                }, null);
                            robot.globalTracer.traceInfo(
                                moduleName, "Set callback event to turn on auto tracking (event=%s)", callbackEvent);
                            // Do zero calibration.
                            robot.zeroCalibrate(null, callbackEvent);
                        }
                    }
                    // Do delay if necessary.
                    double startDelay = autoChoices.startDelay;
                    if (startDelay > 0.0)
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + startDelay + "s.");
                        timer.set(startDelay, event);
                        sm.waitForEvents(State.DELAY_DONE, event);
                    }
                    else
                    {
                        sm.setState(State.DELAY_DONE);
                    }
                    break;

                case DELAY_DONE:
                    if (autoChoices.depotPickup &&
                        (autoChoices.startPos == AutoStartPos.START_POS_DEPOT ||
                         autoChoices.startPos == AutoStartPos.START_POS_CENTER && autoChoices.moveTo == MoveTo.DEPOT))
                    {
                        nextState = State.PICKUP_DEPOT;
                    }
                    else if (autoChoices.outpostPickup &&
                             (autoChoices.startPos == AutoStartPos.START_POS_OUTPOST ||
                              autoChoices.startPos == AutoStartPos.START_POS_CENTER &&
                              autoChoices.moveTo == MoveTo.OUTPOST))
                    {
                        nextState = State.PICKUP_OUTPOST;
                    }
                    else if (autoChoices.neutralZonePickup &&
                             (autoChoices.startPos == AutoStartPos.START_POS_DEPOT ||
                              autoChoices.startPos == AutoStartPos.START_POS_OUTPOST))
                    {
                        nextState = State.CREATE_NEUTRAL_ZONE_PATH;
                    }
                    else if (autoChoices.doClimb)
                    {
                        nextState = State.GO_TO_CLIMB_POS;
                    }
                    else
                    {
                        nextState = State.DONE;
                    }
                    sm.setState(nextState);
                    break;

                case PICKUP_DEPOT:
                    pickupPose = RobotParams.Game.BLUE_DEPOT_PICKUP_POSE;
                    intermediatePose = pickupPose.clone();
                    endPose = pickupPose.clone();
                    intermediatePose.x += 18.0;
                    endPose.y -= 40.0;

                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(1.0, null)
                            .setNoOscillation(true)
                            .setPath(
                                false,
                                robot.adjustPathByAlliance(autoChoices.alliance, intermediatePose, pickupPose, endPose))
                            .setWaypointCallback(
                                (ctxt, canceled) ->
                                {
                                    TrcPurePursuitDrive.WaypointContext wpCtxt =
                                        (TrcPurePursuitDrive.WaypointContext) ctxt;
                                    robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
                                    if (robot.visionLocalizer != null)
                                    {
                                        robot.visionLocalizer.setWaypointMode(wpCtxt.index);
                                    }
                                    if (wpCtxt.index == 2)
                                    {
                                        // At depotPickupPose.
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.3, null);
                                        if (robot.intakeSubsystem != null)
                                        {
                                            // Turning on Intake will deploy hopper too.
                                            robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                                        }
                                    }
                                }));
                    robot.shooterSubsystem.enableGoalTracking(true, false, true, true);
                    sm.waitForEvents(State.FINISH_PICKUP, event);
                    break;

                case PICKUP_OUTPOST:
                    pickupPose = RobotParams.Game.BLUE_OUTPOST_PICKUP_POSE;
                    intermediatePose = pickupPose.clone();
                    intermediatePose.x += 48.0;

                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }

                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(0.6, null)
                            .setNoOscillation(true)
                            .setPath(
                                false, robot.adjustPathByAlliance(autoChoices.alliance, intermediatePose, pickupPose))
                            .setWaypointCallback(
                                (ctxt, canceled) ->
                                {
                                    TrcPurePursuitDrive.WaypointContext wpCtxt =
                                        (TrcPurePursuitDrive.WaypointContext) ctxt;
                                    robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
                                    if (robot.visionLocalizer != null)
                                    {
                                        robot.visionLocalizer.setWaypointMode(wpCtxt.index);
                                    }
                                    if (wpCtxt.index == 1)
                                    {
                                        // At intermediatePose.
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.3, null);
                                    }
                                }));
                    robot.shooterSubsystem.enableGoalTracking(true, false, true, true);    
                    sm.waitForEvents(State.OUTPOST_DELAY, event);
                    break;

                case OUTPOST_DELAY:
                    timer.set(2.0, event);
                    sm.waitForEvents(State.FINISH_PICKUP, event);
                    break;
                
                case FINISH_PICKUP:
                    // if (robot.intakeSubsystem != null)
                    // {
                    //     robot.intakeSubsystem.setIntakeEnabled(false);
                    // }
                    sm.setState(State.SHOOT_FUEL);
                    break;
                
                case SHOOT_FUEL:
                    nextState = autoChoices.doClimb? State.GO_TO_CLIMB_POS: State.DONE;
                    if (robot.shooterSubsystem != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, true, true, false);
                        sm.waitForEvents(nextState, event);
                    }
                    else
                    {
                        sm.setState(nextState);
                    }
                    break;

                case CREATE_NEUTRAL_ZONE_PATH:
                    atDepot = autoChoices.startPos == AutoStartPos.START_POS_DEPOT || 
                              autoChoices.startPos == AutoStartPos.START_POS_CENTER &&
                              autoChoices.moveTo == MoveTo.DEPOT;

                    // (167.7345,291.47,-90.0) or (167.7345,26.22,90.0)
                    startPose = atDepot? RobotParams.Game.STARTPOS_BLUE_DEPOT: RobotParams.Game.STARTPOS_BLUE_OUTPOST;
                    // (281.61,261.8,-90.0) or (281.61,55.89,90.0)
                    pickupPose = atDepot?
                        RobotParams.Game.BLUE_DEPOT_NEUTRAL_PICKUP_POSE.clone():
                        RobotParams.Game.BLUE_OUTPOST_NEUTRAL_PICKUP_POSE.clone();
                    endPose = pickupPose.clone();
                    // (281.61,111.8,-90.0) or (281.61,205.89,90.0)
                    endPose.y -= atDepot? 95.0: -95.0;    // Plow distance
                    intermediatePose = pickupPose.clone();
                    // (281.61,279.8,-90.0) or (281.61,37.89,90.0)
                    intermediatePose.y -= atDepot? -18.0: 18.0;
                    neutralZonePath = new TrcPose2d[] {intermediatePose, pickupPose, endPose};
                    robot.globalTracer.traceInfo(
                        moduleName, "NeutralZonePath:\nstartPose=%s\nintermediatePose=%s\npickupPose=%s\nendPose=%s",
                        startPose, intermediatePose, pickupPose, endPose);

                    TrcPose2d returnIntermediatePose = intermediatePose.clone();
                    returnIntermediatePose.angle = 180.0;
                    TrcPose2d returnPose = startPose.clone();
                    returnPose.angle = 180.0;
                    returnPose.y -= atDepot? 19.0 : -10.0;
                    returnPose.x -= atDepot? 40.0: 24.0;
                    if (!atDepot)
                    {
                        TrcPose2d outpostPickupPose = RobotParams.Game.BLUE_OUTPOST_PICKUP_POSE;
                        // TrcPose2d outpostIntermediatePose = outpostPickupPose.clone();
                        // outpostIntermediatePose.x += 48.0;
                        neutralZoneReturnPath = new TrcPose2d[] {pickupPose, returnIntermediatePose, returnPose, outpostPickupPose};
                    }
                    else
                    {
                        TrcPose2d depotPickupPose = RobotParams.Game.BLUE_DEPOT_PICKUP_POSE;
                        TrcPose2d depotEndPose = depotPickupPose.clone();
                        depotEndPose.x -= 45.0;
                        neutralZoneReturnPath = new TrcPose2d[] {pickupPose, returnIntermediatePose, returnPose, depotPickupPose, depotEndPose};
                    }
                    robot.globalTracer.traceInfo(
                        moduleName,
                        "NeutralZoneReturnPath:\nrobotPose=%s\npickupPose=%s\nintermediatePose=%s\nreturnPose=%s",
                        robot.robotBase.driveBase.getFieldPosition(), pickupPose, returnIntermediatePose, returnPose);

                    sm.setState(State.CYCLE_NEUTRAL_ZONE);
                    break;

                case CYCLE_NEUTRAL_ZONE:
                    if (currentNeutralZoneCycles > 0)
                    {
                        robot.autoShootTask.cancel();
                        neutralZonePath[0].angle = 0.0;
                    }

                    final double increment = 36.0;
                    if (currentNeutralZoneCycles > 0)
                    {
                        if (atDepot)
                        {
                            pickupPose.y -= increment;
                            endPose.y -= increment;
                        }
                        else
                        {
                            pickupPose.y += increment;
                            endPose.y += increment;
                        }
                    }

                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }

                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(0.65, null)
                            .setNoOscillation(true)
                            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, neutralZonePath))
                            .setWaypointCallback(
                                (ctxt, canceled) ->
                                {
                                    TrcPurePursuitDrive.WaypointContext wpCtxt =
                                        (TrcPurePursuitDrive.WaypointContext) ctxt;
                                    robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
                                    if (robot.visionLocalizer != null)
                                    {
                                        robot.visionLocalizer.setWaypointMode(wpCtxt.index);
                                    }
                                    if (wpCtxt.index == 2)
                                    {
                                        // At pickupPose.
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.4, null);
                                        if (autoChoices.passback == PassBack.PASS_BACK && robot.autoShootTask != null)
                                        {
                                            robot.autoShootTask.autoShoot(null, null, false, false, false);
                                        }
                                    }
                                }));
                    robot.shooterSubsystem.enableGoalTracking(true, false, true, true);
                    sm.waitForEvents(State.RETURN_TO_SCORE_POS, event);
                    break;

                case RETURN_TO_SCORE_POS:
                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(false);
                    }

                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.cancel();
                    }

                    // Going back the same route we came, just in reverse.
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(0.7, null)
                            .setNoOscillation(true)
                            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, neutralZoneReturnPath))
                            .setWaypointCallback(
                                (ctxt, canceled) ->
                                {
                                    TrcPurePursuitDrive.WaypointContext wpCtxt =
                                        (TrcPurePursuitDrive.WaypointContext) ctxt;
                                    robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
                                    if (robot.visionLocalizer != null)
                                    {
                                        robot.visionLocalizer.setWaypointMode(wpCtxt.index);
                                    }
                                    if (wpCtxt.index == 4 || wpCtxt.index == -1)
                                    {
                                        //robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.5);
                                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                                        robot.autoShootTask.autoShoot(null, null, false, true, false);
                                    } 
                                    else if ((wpCtxt.index == 5 || wpCtxt.index == -1) && atDepot)
                                    {
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.85, null);
                                    }
                                }));
                    sm.waitForEvents(State.SHOOT_DELAY, event);
                    break;
                
                case SHOOT_DELAY:
                    nextState = autoChoices.doClimb ? State.GO_TO_CLIMB_POS: State.DONE;
                    timer.set(10.0, event);
                    sm.waitForEvents(nextState, event);
                    break;

                case SHOOT_NEUTRAL_FUEL:
                    nextState = ++currentNeutralZoneCycles < autoChoices.neutralZoneCycles? State.CYCLE_NEUTRAL_ZONE:
                                autoChoices.doClimb? State.GO_TO_CLIMB_POS: State.DONE;
                    robot.globalTracer.traceInfo(moduleName, "Shooting NeutralZone cycle " + currentNeutralZoneCycles);
                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, true, true, false);
                        sm.waitForEvents(nextState, 8.0, event);
                    }
                    else
                    {
                        sm.setState(nextState);
                    }
                    break;

                case GO_TO_CLIMB_POS:
                    // TODO: Code Review - Be careful with the path! You may be coming from different place.
                    // - From the one of three StartPos.
                    // - From Outpost
                    // - From Depot
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setNoOscillation(true)
                            .setPath(
                                false,
                                robot.adjustPoseByAlliance(
                                    autoChoices.alliance, RobotParams.Game.BLUE_CLIMB_LOOKOUT_POSE)));
                    sm.waitForEvents(State.CLIMB, event);
                    break;

                case CLIMB:
                    if (robot.climberSubsystem != null)
                    {
                        double climbDelay =
                            RobotParams.Game.AUTONOMOUS_PERIOD - TrcTimer.getModeElapsedTime() - 3.5;
                        robot.autoClimbTask.autoClimb(
                            null, event, autoChoices.alliance, autoChoices.climbSide, climbDelay > 0.0? climbDelay: 0.0);
                        sm.waitForEvents(State.DONE, event);
                    }
                    else
                    {
                        sm.setState(State.DONE);
                    }
                    break;

                case DONE:
                default:
                    // We are done.
                    sm.stop();
                    break;
            }
            robot.globalTracer.tracePostStateInfo(
                sm.toString(), state, robot.robotBase.driveBase, robot.robotBase.pidDrive,
                robot.robotBase.purePursuitDrive, null);
        }

        return !sm.isEnabled();
    }   //runCmdTask

}   //class CmdRebuiltAuto
