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


import java.util.Arrays;
import java.util.List;

import pathinglib.ChoreoPath;
import pathinglib.PathingMgr;
import pathinglib.TrajectoryDrive;
import teamcode.FrcAuto;
import teamcode.FrcAuto.AutoStartPos;
import teamcode.FrcAuto.SweepDistance;
import teamcode.FrcAuto.Type;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.autotasks.TaskAutoClimb.ClimbSide;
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
public class CmdDcmpAuto extends TrcCommand
{
    private static final String moduleName = CmdDcmpAuto.class.getSimpleName();

    private enum State
    {
        START,
        PICKUP_DEPOT,
        SHOOT_DEPOT,
        GO_TO_CLIMB_POS,
        AUTO_CLIMB,
        NEUTRAL_ZONE_PICKUP,
        // RETURN_TO_SCORE_NEUTRAL,
        SHOOT_NEUTRAL_FUEL,
        HUB_PICKUP,
        // RETURN_TO_SCORE_HUB,
        SHOOT_HUB_FUEL,
        DONE
    }   //enum State

    private final Robot robot;
    private final FrcAuto.AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;

    private TrcPose2d[] neutralZonePath = null;
    // private TrcPose2d[] neutralZoneReturnPath = null;
    private TrcPose2d[] hubPath = null;
    // private TrcPose2d[] hubReturnPath = null;

    private TrcPose2d[] depotTrenchSweep = RobotParams.Game.blueDoubleSweepDepotTrenchPath;
    private TrcPose2d[] outpostTrenchSweep = RobotParams.Game.blueDoubleSweepOutpostTrenchPath;
    private TrcPose2d[] depotBumpSweep = RobotParams.Game.blueDoubleSweepDepotBumpPath;
    private TrcPose2d[] outpostBumpSweep = RobotParams.Game.blueDoubleSweepOutpostBumpPath;

    // The Choreo paths that replace the two pure pursuit paths, null to drive those.
    private ChoreoPath neutralZoneChoreoPath = null;
    private ChoreoPath hubChoreoPath = null;
    private double choreoExtraTime = 0.0;

    boolean atDepot = false;
    boolean isTrench = false;

    public TrcPose2d[] getAdjustedSweepPath(TrcPose2d[] basePath, SweepDistance distance)
    {
        TrcPose2d[] adjustedPath = basePath.clone();
        // The sweep heading keeps the sign of the base path's second waypoint (110 or 90 degrees either way).
        double sign = (basePath[1].angle < 0) ? -1.0 : 1.0;
        if (distance == SweepDistance.PUSH_FUEL)
        {
            adjustedPath[1] = new TrcPose2d(311.61, adjustedPath[1].y, 110.0 * sign);
            adjustedPath[2] = new TrcPose2d(311.61, adjustedPath[2].y, 110.0 * sign);
        }
        else if (distance == SweepDistance.STANDARD)
        {
            adjustedPath[1] = new TrcPose2d(306.61, adjustedPath[1].y, 90.0 * sign);
            adjustedPath[2] = new TrcPose2d(306.61, adjustedPath[2].y, 90.0 * sign);
        }
        else if (distance == SweepDistance.SHALLOW_SWEEP)
        {
            adjustedPath[1] = new TrcPose2d(288.61, adjustedPath[1].y, 110.0 * sign);
            adjustedPath[2] = new TrcPose2d(288.61, adjustedPath[2].y, 110.0 * sign);
        }
        return adjustedPath;
    }   //getAdjustedSweepPath

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdDcmpAuto(Robot robot, FrcAuto.AutoChoices autoChoices)
    {
        super(moduleName);
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdDcmpAuto

    /**
     * This method makes the auto drive Choreo paths instead of its pure pursuit paths. They must have a marker at
     * every waypoint.
     *
     * @param neutralZoneChoreoPath specifies the path of the pickup in the neutral zone.
     * @param hubChoreoPath specifies the path of the pickup at the hub.
     * @param extraTime specifies how much longer than planned a drive may take in seconds.
     */
    public void setChoreoPaths(ChoreoPath neutralZoneChoreoPath, ChoreoPath hubChoreoPath, double extraTime)
    {
        this.neutralZoneChoreoPath = neutralZoneChoreoPath;
        this.hubChoreoPath = hubChoreoPath;
        choreoExtraTime = extraTime;
    }   //setChoreoPaths

    /**
     * This method makes the auto drive its pure pursuit paths.
     */
    public void clearChoreoPaths()
    {
        setChoreoPaths(null, null, 0.0);
    }   //clearChoreoPaths

    /**
     * This method starts a Choreo path.
     *
     * @param path specifies the path with a marker at every waypoint.
     */
    private void startChoreoPath(ChoreoPath path)
    {
        double timeout = path.trajectory().duration() + choreoExtraTime;

        setMarkerCallbacks(path);
        if (robot.pathingMgr != null)
        {
            robot.pathingMgr.followTrajectory(null, path.trajectory(), path.markers(), event, timeout);
        }
        else
        {
            robot.trajectoryDrive.start(null, path.trajectory(), path.markers(), event, timeout);
        }
    }   //startChoreoPath

    /**
     * This method drives back to a Choreo path and finishes it, if the robot was pushed off it.
     *
     * @param path specifies the path that just ended, null if it was a pure pursuit path.
     * @return true if the robot is driving back, false if there is nothing to finish or no PathingMgr.
     */
    private boolean resumeChoreoPath(ChoreoPath path)
    {
        boolean resumed = false;

        if (path != null && robot.pathingMgr != null && robot.pathingMgr.getResult() == PathingMgr.Result.OFF_PATH)
        {
            // The push has cleared the callbacks of the markers that are left.
            setMarkerCallbacks(path);
            if (robot.visionLocalizer != null)
            {
                // The wheels may have slipped, so odometry may not know how far the robot was pushed.
                robot.visionLocalizer.setWaypointMode(0);
            }
            resumed = robot.pathingMgr.resume(
                null, robot.pathingMgr.getResumePoint(), event, path.trajectory().duration() + choreoExtraTime);
        }

        return resumed;
    }   //resumeChoreoPath

    /**
     * This method makes the markers of a Choreo path do the same as the waypoints of the pure pursuit paths.
     *
     * @param path specifies the path with a marker at every waypoint.
     */
    private void setMarkerCallbacks(ChoreoPath path)
    {
        List<TrajectoryDrive.Marker> markers = path.markers();

        for (int i = 0; i < markers.size(); i++)
        {
            int index = i;
            markers.get(i).event().setCallback(
                (ctxt, canceled) ->
                {
                    if (canceled) return;
                    if (robot.visionLocalizer != null)
                    {
                        robot.visionLocalizer.setWaypointMode(index);
                    }
                    if (index == 1 && robot.shooterSubsystem != null)
                    {
                        robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                    }
                }, null);
        }
    }   //setMarkerCallbacks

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
        if (robot.pathingMgr != null)
        {
            robot.pathingMgr.cancel();
        }
        if (robot.trajectoryDrive != null)
        {
            robot.trajectoryDrive.cancel(null);
        }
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
double[] timestamps = new double[8];
            // State nextState;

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
                            // robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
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
                    if (autoChoices.startDelay > 0.0)
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + autoChoices.startDelay + "s.");
                        timer.set(autoChoices.startDelay, event);
                        sm.waitForEvents(
                            autoChoices.autoType != Type.CENTER ? State.NEUTRAL_ZONE_PICKUP: State.PICKUP_DEPOT, event);
                    }
                    else
                    {
                        sm.setState(autoChoices.autoType != Type.CENTER ? State.NEUTRAL_ZONE_PICKUP: State.PICKUP_DEPOT);
                    }
                    break;
                
                case PICKUP_DEPOT:
                    TrcPose2d depotPickupPose = RobotParams.Game.BLUE_DEPOT_PICKUP_POSE;
                    TrcPose2d depotEndPose = depotPickupPose.clone();
                    depotEndPose.x -= 35.0;
                    TrcPose2d[] depotPickupPath = new TrcPose2d[] {depotPickupPose, depotEndPose};

                    robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(0.5, null)
                            .setNoOscillation(true)
                            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, depotPickupPath))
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
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.8, null);
                                       // robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                                    } 
                                }));
                    robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                    sm.waitForEvents(State.SHOOT_DEPOT, event);
                    break;
            
                case SHOOT_DEPOT:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, true, true, false);
                        sm.waitForEvents(
                            autoChoices.doClimb ? State.GO_TO_CLIMB_POS: State.DONE, autoChoices.doClimb ? 7.0: 15.0,
                            event);
                    }
                    else
                    {
                        sm.setState(autoChoices.doClimb ? State.GO_TO_CLIMB_POS: State.DONE);
                    }
                    break;
                
                case GO_TO_CLIMB_POS:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.cancel();
                    }
                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(false);
                    }

                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(0.8, null)
                            .setNoOscillation(true)
                            .setPath(true, new TrcPose2d(-25.0, 0.0, 0.0)));
                    sm.waitForEvents(State.AUTO_CLIMB, event);
                    break;
                
                case AUTO_CLIMB:
                    if (robot.climberSubsystem != null)
                    {
                        // double climbDelay =
                        //     RobotParams.Game.AUTONOMOUS_PERIOD - TrcTimer.getModeElapsedTime() - 3.5;
                        robot.autoClimbTask.autoClimb(
                            null, event, autoChoices.alliance, ClimbSide.DEPOT, 0.0);
                        sm.waitForEvents(State.DONE, event);
                    }
                    else
                    {
                        sm.setState(State.DONE);
                    }
                    break;
                
                case NEUTRAL_ZONE_PICKUP:
                    if (neutralZoneChoreoPath != null)
                    {
                        if (robot.intakeSubsystem != null)
                        {
                            robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                        }
                        startChoreoPath(neutralZoneChoreoPath);
                        sm.waitForEvents(State.SHOOT_NEUTRAL_FUEL, event);
                        break;
                    }

// timestamps[0] = TrcTimer.getModeElapsedTime();
//                     atDepot = startPos == AutoStartPos.START_POS_DEPOT;
//                     isTrench = type == Type.TRENCH;

//                     TrcPose2d[] fullPath;
//                     if (atDepot)
//                     {
//                         fullPath = isTrench ? depotTrenchSweep : depotBumpSweep;
//                     }
//                     else
//                     {
//                         fullPath = isTrench ? outpostTrenchSweep : outpostBumpSweep;
//                     }

//                     TrcPose2d[] adjustedFullPath = getAdjustedSweepPath(fullPath, sweepDistance);
//                     TrcPose2d neutralExtraPoint = adjustedFullPath[4].clone();
//                     neutralExtraPoint.x -= 13.0;
//                     if (sweepDistance == SweepDistance.SHALLOW_SWEEP)
//                     {
//                         adjustedFullPath[3].x = 276.61;
//                     }
//                     neutralZonePath = new TrcPose2d[] {adjustedFullPath[0], adjustedFullPath[1], adjustedFullPath[2], adjustedFullPath[3], adjustedFullPath[4], neutralExtraPoint};

//                     // if (atDepot)
//                     // {
                        
//                     //     neutralZonePath = isTrench ? 
//                     //         new TrcPose2d[] {depotTrenchSweep[0], depotTrenchSweep[1], depotTrenchSweep[2]}:
//                     //         new TrcPose2d[] {depotBumpSweep[0], depotBumpSweep[1], depotBumpSweep[2]};
//                     // }
//                     // else
//                     // {
//                     //     neutralZonePath = isTrench ? 
//                     //         new TrcPose2d[] {outpostTrenchSweep[0], outpostTrenchSweep[1], outpostTrenchSweep[2]}:
//                     //         new TrcPose2d[] {outpostBumpSweep[0], outpostBumpSweep[1], outpostBumpSweep[2]};
//                     // }

// timestamps[1] = TrcTimer.getModeElapsedTime();
//                     if (robot.intakeSubsystem != null)
//                     {
//                         robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
//                     }
// timestamps[2] = TrcTimer.getModeElapsedTime();

//                     robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
//                     robot.robotBase.purePursuitDrive.start(
//                         null, event, 0.0, false,
//                         (ctxt, canceled) ->
//                         {
//                             TrcPurePursuitDrive.WaypointContext wpCtxt = (TrcPurePursuitDrive.WaypointContext) ctxt;
//                             robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
//                             robot.visionLocalizer.setWaypointMode(wpCtxt.index);
//                             if (wpCtxt.index == 1)
//                             {
//                                 robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
//                             }
//                             if (wpCtxt.index == 2)
//                             {
//                                 robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.7);
//                             }
//                             if (wpCtxt.index == 3)
//                             {
//                                 //robot.intakeSubsystem.setIntakeEnabled(false);
//                                 robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.8);
//                             }
//                             if (wpCtxt.index == 4)
//                             {
//                                 robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
//                             }
//                             if (wpCtxt.index == 5)
//                             {
//                                 robot.robotBase.purePursuitDrive.cancel();
//                             }
//                         },
//                         robot.adjustPathByAlliance(alliance, neutralZonePath));
// timestamps[3] = TrcTimer.getModeElapsedTime();
//                     // robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
// timestamps[4] = TrcTimer.getModeElapsedTime();
//                     sm.waitForEvents(State.SHOOT_NEUTRAL_FUEL, event);
// robot.globalTracer.traceErr("DEBUG_PERF", "NeutralZonePickupTimestamps=" + Arrays.toString(timestamps));

timestamps[0] = TrcTimer.getModeElapsedTime();
                    atDepot = autoChoices.startPos == AutoStartPos.START_POS_DEPOT;
                    isTrench = autoChoices.autoType == Type.TRENCH;

                    TrcPose2d[] fullPath;
                    if (atDepot)
                    {
                        fullPath = isTrench ? RobotParams.Game.blueDoubleSweepDepotShallowPath : RobotParams.Game.blueDoubleSweepDepotShallowPath; //TODO: Fix this line when cleaning up
                    }
                    else
                    {
                        fullPath = isTrench ? RobotParams.Game.blueDoubleSweepOutpostShallowPath : RobotParams.Game.blueDoubleSweepOutpostShallowPath; //TODO: Fix this line when cleaning up
                    }

                    // TrcPose2d[] adjustedFullPath = getAdjustedSweepPath(fullPath, sweepDistance);
                    TrcPose2d neutralExtraPoint = fullPath[6].clone();
                    neutralExtraPoint.x -= 13.0;
                    // if (sweepDistance == SweepDistance.SHALLOW_SWEEP)
                    // {
                    //     adjustedFullPath[3].x = 276.61;
                    // }
                    neutralZonePath = new TrcPose2d[] {fullPath[0], fullPath[1], fullPath[2], fullPath[3], fullPath[4], fullPath[5], fullPath[6], neutralExtraPoint};

                    // if (atDepot)
                    // {
                        
                    //     neutralZonePath = isTrench ? 
                    //         new TrcPose2d[] {depotTrenchSweep[0], depotTrenchSweep[1], depotTrenchSweep[2]}:
                    //         new TrcPose2d[] {depotBumpSweep[0], depotBumpSweep[1], depotBumpSweep[2]};
                    // }
                    // else
                    // {
                    //     neutralZonePath = isTrench ? 
                    //         new TrcPose2d[] {outpostTrenchSweep[0], outpostTrenchSweep[1], outpostTrenchSweep[2]}:
                    //         new TrcPose2d[] {outpostBumpSweep[0], outpostBumpSweep[1], outpostBumpSweep[2]};
                    // }

timestamps[1] = TrcTimer.getModeElapsedTime();
                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }
timestamps[2] = TrcTimer.getModeElapsedTime();

                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(1.0, null)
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
                            
                                    // Main auto
                                    if (wpCtxt.index == 1)
                                    {
                                        robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                                    }
                                    if (wpCtxt.index == 2)
                                    {
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.7, null);
                                    }
                                    if (wpCtxt.index == 3)
                                    {
                                        //robot.intakeSubsystem.setIntakeEnabled(false);
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.8, null);
                                    }
                                    if (wpCtxt.index == 4)
                                    {
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(1.0, 1.0);
                                    }
                                    if (wpCtxt.index == 7)
                                    {
                                        robot.robotBase.purePursuitDrive.cancel();
                                    }

                                    // Disrupt auto
                                    // if (wpCtxt.index == 1)
                                    // {
                                    //     robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                                    // }
                                    // if (wpCtxt.index == 3)
                                    // {
                                    //     robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.7);
                                    //     robot.robotBase.purePursuitDrive.setRotOutputLimit(1.0);
                                    // }
                                    // if (wpCtxt.index == 5)
                                    // {
                                    //     robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                                    //     // robot.robotBase.purePursuitDrive.setRotOutputLimit(1.0);
                                    // }
                                    // if (wpCtxt.index == 7)
                                    // {
                                    //     robot.robotBase.purePursuitDrive.cancel();
                                    // }
                                }));
timestamps[3] = TrcTimer.getModeElapsedTime();
                    // robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
timestamps[4] = TrcTimer.getModeElapsedTime();
                    sm.waitForEvents(State.SHOOT_NEUTRAL_FUEL, event);
robot.globalTracer.traceInfo("DEBUG_PERF", "NeutralZonePickupTimestamps=" + Arrays.toString(timestamps));
                    break;
                
                // case RETURN_TO_SCORE_NEUTRAL:
                //     if (atDepot)
                //     {
                //         neutralZoneReturnPath = isTrench ?
                //             new TrcPose2d[] {depotTrenchSweep[3], depotTrenchSweep[4]}:
                //             new TrcPose2d[] {depotBumpSweep[3], depotBumpSweep[4]};
                //     }
                //     else
                //     {
                //         neutralZoneReturnPath = isTrench ?
                //             new TrcPose2d[] {outpostTrenchSweep[3], outpostTrenchSweep[4]}:
                //             new TrcPose2d[] {outpostBumpSweep[3], outpostBumpSweep[4]};
                //     }

                //     if (robot.intakeSubsystem != null)
                //     {
                //         robot.intakeSubsystem.setIntakeEnabled(false);
                //     }
                //     robot.robotBase.purePursuitDrive.setMoveOutputLimit(isTrench ? 0.8: 0.75);
                //     robot.robotBase.purePursuitDrive.start(
                //         null, event, 0.0, false,
                //         (ctxt, canceled) ->
                //         {
                //             TrcPurePursuitDrive.WaypointContext wpCtxt = (TrcPurePursuitDrive.WaypointContext) ctxt;
                //             robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
                //             robot.visionLocalizer.setWaypointMode(wpCtxt.index);
                //             if (isTrench)
                //             {
                //                 if (wpCtxt.index == 1)
                //                 {
                //                     robot.robotBase.purePursuitDrive.setMoveOutputLimit(1.0);
                //                 }
                //             }
                //         },
                //         robot.adjustPathByAlliance(alliance, neutralZoneReturnPath));
                //     sm.waitForEvents(State.SHOOT_NEUTRAL_FUEL, event);
                //     break;
                
                case SHOOT_NEUTRAL_FUEL:
                    if (resumeChoreoPath(neutralZoneChoreoPath))
                    {
                        sm.waitForEvents(State.SHOOT_NEUTRAL_FUEL, event);
                        break;
                    }

                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }

                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, true, true, false);
                        sm.waitForEvents(State.HUB_PICKUP, 4.5, event);
                    }
                    else
                    {
                        sm.setState(State.HUB_PICKUP);
                    }
                    break;
                
                case HUB_PICKUP:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.cancel();
                    }

                    if (hubChoreoPath != null)
                    {
                        startChoreoPath(hubChoreoPath);
                        sm.waitForEvents(State.SHOOT_HUB_FUEL, event);
                        break;
                    }

                    if (atDepot)
                    {
                        TrcPose2d hubDepotExtraPose = isTrench ? depotTrenchSweep[12].clone(): depotBumpSweep[12].clone();
                        hubDepotExtraPose.x -= 13.0;
                        hubPath = isTrench ?
                            new TrcPose2d[] {depotTrenchSweep[5], depotTrenchSweep[6], depotTrenchSweep[7], depotTrenchSweep[8], depotTrenchSweep[9], depotTrenchSweep[10], depotTrenchSweep[11], depotTrenchSweep[12], hubDepotExtraPose}:
                            new TrcPose2d[] {depotBumpSweep[5], depotBumpSweep[6], depotBumpSweep[7], depotBumpSweep[8], depotBumpSweep[9], depotBumpSweep[10], depotBumpSweep[11], depotBumpSweep[12], hubDepotExtraPose};
                    }
                    else
                    {
                        TrcPose2d hubOutpostExtraPose = isTrench ? outpostTrenchSweep[12].clone() : outpostBumpSweep[12].clone();
                        hubOutpostExtraPose.x -= 13.0;
                        hubPath = isTrench ?
                            new TrcPose2d[] {outpostTrenchSweep[5], outpostTrenchSweep[6], outpostTrenchSweep[7], outpostTrenchSweep[8], outpostTrenchSweep[9], outpostTrenchSweep[10], outpostTrenchSweep[11], outpostTrenchSweep[12], hubOutpostExtraPose}:
                            new TrcPose2d[] {outpostBumpSweep[5], outpostBumpSweep[6], outpostBumpSweep[7], outpostBumpSweep[8], outpostBumpSweep[9], outpostBumpSweep[10], outpostBumpSweep[11], outpostBumpSweep[12], hubOutpostExtraPose};
                    }
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setOutputLimits(0.8, 0.85)
                            .setNoOscillation(true)
                            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, hubPath))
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
                                        if (robot.shooterSubsystem != null)
                                        {
                                            robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                                        }
                                    }
                                    if (!isTrench)
                                    {
                                        if (wpCtxt.index == 5)
                                        {
                                            robot.robotBase.purePursuitDrive.setCurrentOutputLimits(1.0, null);
                                        }
                                    }
                                    if (wpCtxt.index == 7)
                                    {
                                        //robot.intakeSubsystem.setIntakeEnabled(false);
                                    }
                                    if (wpCtxt.index == 8)
                                    {
                                        robot.robotBase.purePursuitDrive.cancel();
                                    }
                                }));
                    sm.waitForEvents(State.SHOOT_HUB_FUEL, event);
                    break;

                // case RETURN_TO_SCORE_HUB:
                //     if (atDepot)
                //     {
                //         hubReturnPath = new TrcPose2d[] {depotTrenchSweep[11], depotTrenchSweep[12]};
                //     }
                //     else
                //     {
                //         hubReturnPath = new TrcPose2d[] {outpostTrenchSweep[11], outpostTrenchSweep[12]};
                //     }

                //     if (robot.intakeSubsystem != null)
                //     {
                //         robot.intakeSubsystem.setIntakeEnabled(false);
                //     }

                //     robot.robotBase.purePursuitDrive.setMoveOutputLimit(0.50);
                //     robot.robotBase.purePursuitDrive.start(
                //         null, event, 0.0, false,
                //         (i, wp) ->
                //         {
                //             robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + i);
                //             robot.visionLocalizer.setWaypointMode(i);
                //         },
                //         robot.adjustPathByAlliance(alliance, hubReturnPath));
                //     sm.waitForEvents(State.SHOOT_HUB_FUEL, event);
                //     break;
                
                case SHOOT_HUB_FUEL:
                    if (resumeChoreoPath(hubChoreoPath))
                    {
                        sm.waitForEvents(State.SHOOT_HUB_FUEL, event);
                        break;
                    }

                    if (robot.intakeSubsystem != null)
                    {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }

                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, true, true, false);
                        sm.waitForEvents(State.DONE, 0.0, event);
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

}   //class CmdDcmpAuto
