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
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.autotasks.TaskAutoClimb.ClimbSide;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.Intake.Params;
import trclib.drivebase.TrcSwerveDrive;
import trclib.pathdrive.TrcPose2d;
import trclib.pathdrive.TrcPurePursuitDrive;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements an autonomous strategy.
 */
public class CmdDisruptAuto extends TrcCommand {
    private static final String moduleName = CmdDisruptAuto.class.getSimpleName();

    private enum State {
        START,
        GO_TO_NEUTRAL,
        X_AND_WAIT,
        NEUTRAL_ZONE_RETURN_AND_SHOOT,
        AUTO_CLIMB,
        DONE
    } // enum State

    private final Robot robot;
    private final FrcAuto.AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcEvent driveEvent;
    private final TrcEvent shootEvent;
    private final TrcStateMachine<State> sm;

    boolean atDepot = false;
    boolean isTrench = false;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot       specifies the robot object for providing access to various
     *                    global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdDisruptAuto(Robot robot, FrcAuto.AutoChoices autoChoices) {
        super(moduleName);
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        driveEvent = new TrcEvent(moduleName + ".driveEvent");
        shootEvent = new TrcEvent(moduleName + ".shootEvent");
        sm = new TrcStateMachine<>(moduleName);
    } // CmdDcmpAuto

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand() {
        sm.start(State.START);
    } // startCommand

    /**
     * This method is called when the command is completed or canceled to stop what it is doing.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed) {
        timer.cancel();
        if (robot.autoShootTask != null && robot.autoShootTask.isActive()) {
            robot.autoShootTask.cancel();
        }
        if (robot.shooterSubsystem != null) {
            robot.shooterSubsystem.disableGoalTracking();
        }
        if (robot.robotBase != null && robot.robotBase.driveBase instanceof TrcSwerveDrive) {
            ((TrcSwerveDrive) robot.robotBase.driveBase).setXModeEnabled(moduleName, false);
        }
        sm.stop();
    } // stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of
     *                    the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime) {
        State state = sm.checkReadyAndGetState();

        if (state == null) {
            robot.dashboard.displayPrintf(15, "State: disabled or waiting (nextState=" + sm.getNextState() + ")...");
        } else {
            // State nextState;

            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state) {
                case START:
                    // Set robot location according to auto choices.
                    robot.setRobotStartPosition(autoChoices);

                    if (robot.shooterSubsystem != null) {
                        if (Shooter.Params.TURRET_HAS_ABS_ENC) {
                            // robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                            robot.zeroCalibrate(null, null);
                        } else {
                            TrcEvent callbackEvent = new TrcEvent(moduleName + ".goalTrackingCallbackEvent");
                            // Turn on AutoGoalTracking once the turret is zero calibrated.
                            callbackEvent.setCallback(
                                    (ctxt, canceled) -> {
                                        robot.globalTracer.traceInfo(
                                                moduleName, "***** Enable GoalTracking on turret only (canceled=%s).",
                                                canceled);
                                        if (!canceled) {
                                            robot.shooterSubsystem.enableGoalTracking(false, false, true, true);
                                        }
                                    }, null);
                            robot.globalTracer.traceInfo(
                                    moduleName, "Set callback event to turn on auto tracking (event=%s)",
                                    callbackEvent);
                            // Do zero calibration.
                            robot.zeroCalibrate(null, callbackEvent);
                        }
                    }
                    // Do delay if necessary - in the case of disrupt, we need to wait until the
                    // opponent robot has passed us
                    double startDelay = autoChoices.startDelay;
                    if (startDelay > 0.0) {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + startDelay + "s.");
                        timer.set(startDelay, event);
                        sm.waitForEvents(State.GO_TO_NEUTRAL, event);
                    } else {
                        sm.setState(State.GO_TO_NEUTRAL);
                    }
                    break;

                case GO_TO_NEUTRAL:
                    atDepot = autoChoices.startPos == AutoStartPos.START_POS_DEPOT;
                    TrcPose2d[] neutralPathOutDepot = new TrcPose2d[] {
                            new TrcPose2d(281.61, 295.80, -90.00),
                            new TrcPose2d(325.60, 272.02, -130.00),
                            new TrcPose2d(335.74, 217.66, -180.00)
                    };
                    TrcPose2d[] neutralPathOutOutpost = new TrcPose2d[] {
                            new TrcPose2d(281.61, 21.89, 90.00),
                            new TrcPose2d(325.60, 45.67, 130.00),
                            new TrcPose2d(335.74, 100.03, 180.00)
                    };
                    TrcPose2d[] exitPath = atDepot ? neutralPathOutDepot : neutralPathOutOutpost;
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(event)
                            .setNoOscillation(true)
                            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, exitPath)));
                    sm.waitForEvents(State.X_AND_WAIT, event);
                    break;

                case X_AND_WAIT:
                    if (robot.robotBase != null && robot.robotBase.driveBase instanceof TrcSwerveDrive) {
                        ((TrcSwerveDrive) robot.robotBase.driveBase).setXModeEnabled(moduleName, true);
                    }
                    timer.set(5.0, event); // TODO: Make configurable
                    sm.waitForEvents(State.NEUTRAL_ZONE_RETURN_AND_SHOOT, event);
                    break;

                case NEUTRAL_ZONE_RETURN_AND_SHOOT:
                    if (robot.robotBase != null && robot.robotBase.driveBase instanceof TrcSwerveDrive) {
                        ((TrcSwerveDrive) robot.robotBase.driveBase).setXModeEnabled(moduleName, false);
                    }
                    // event.clear(); // Adding this here because no clue what the event is going at this point and we
                                   // aren't registering the new one until like 5 years later
                    if (robot.intakeSubsystem != null) {
                        robot.intakeSubsystem.setIntakeEnabled(true, Params.INTAKE_AUTO_POWER);
                    }
                    TrcPose2d[] neutralPathReturnDepot = new TrcPose2d[] {
                            new TrcPose2d(300.73, 260.45, -90.00),
                            new TrcPose2d(293.79, 164.45, -90.00),
                            new TrcPose2d(301.61, 278.80, 0.00),
                            new TrcPose2d(151.73, 287.80, 0.00), // Standard Trench Auton End Point
                            new TrcPose2d(78.07, 258.14, 45.00), // Climb wp1
                            new TrcPose2d(48.00, 208.40, 90.00) // Climb Pos End Point
                    };
                    TrcPose2d[] neutralPathReturnOutpost = new TrcPose2d[] {
                            new TrcPose2d(300.73, 57.24, 90.00),
                            new TrcPose2d(293.79, 153.24, 90.00),
                            new TrcPose2d(301.61, 38.89, 0.00),
                            new TrcPose2d(151.73, 29.89, 0.00), // Standard Trench Auton End Point
                            new TrcPose2d(78.07, 59.55, -45.00), // Climb wp1
                            new TrcPose2d(48.00, 109.29, -90.00) // Climb Pos End Point
                    };

                    TrcPose2d[] returnPath = atDepot ? neutralPathReturnDepot : neutralPathReturnOutpost;
                    // Increasing rot limit to turn quickly
                    robot.robotBase.purePursuitDrive.start(
                        new TrcPurePursuitDrive.PathParams()
                            .setCompletionEvent(driveEvent)
                            .setOutputLimits(1.0, 0.8)
                            .setNoOscillation(true)
                            .setPath(false, robot.adjustPathByAlliance(autoChoices.alliance, returnPath))
                            .setWaypointCallback(
                                (ctxt, canceled) -> {
                                    TrcPurePursuitDrive.WaypointContext wpCtxt =
                                        (TrcPurePursuitDrive.WaypointContext) ctxt;
                                    robot.globalTracer.traceInfo(moduleName, "WaypointHandler: index=" + wpCtxt.index);
                                    if (robot.visionLocalizer != null)
                                    {
                                        robot.visionLocalizer.setWaypointMode(wpCtxt.index);
                                    }
                                    if (wpCtxt.index == 1) {
                                        // Intaking, set to lower speed
                                        // Resetting rot limit to 0.5 after turning
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.6, 0.5);
                                    } else if (wpCtxt.index == 2) {
                                        // End of intake, restore higher speed and disable intake
                                        if (robot.intakeSubsystem != null) {
                                            robot.intakeSubsystem.setIntakeEnabled(false);
                                        }
                                        robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.8, null);
                                    } else if (wpCtxt.index == 4) {

                                        if (robot.intakeSubsystem != null) {
                                            robot.intakeSubsystem.setIntakeEnabled(true, 0.2); // Just agitation
                                        }
                                        if (robot.autoShootTask != null) {
                                            // Enable SOTM/Shoot in place
                                            robot.autoShootTask.autoShoot(
                                                    null, autoChoices.doClimb ? null : shootEvent, true, true, false);
                                        }

                                        if (!autoChoices.doClimb) {
                                            // If we aren't climbing, exit and shoot in place
                                            robot.robotBase.purePursuitDrive.cancel();
                                        } else {
                                            // Slow down for SOTM
                                            robot.robotBase.purePursuitDrive.setCurrentOutputLimits(0.1, null);
                                        }
                                    }
                                }));
                    if (autoChoices.doClimb) {
                        sm.waitForEvents(State.AUTO_CLIMB, 6.0, driveEvent);
                    } else if (robot.autoShootTask != null) {
                        sm.waitForEvents(State.DONE, 6.0, shootEvent);
                    } else {
                        sm.waitForEvents(State.DONE, 6.0, driveEvent);
                    }
                    break;

                case AUTO_CLIMB:
                    if (robot.autoShootTask != null && robot.autoShootTask.isActive()) {
                        // Cancel the shoot task in case we timed out
                        robot.autoShootTask.cancel();
                    }
                    if (robot.climberSubsystem != null && robot.autoClimbTask != null) {
                        double climbDelay = RobotParams.Game.AUTONOMOUS_PERIOD - TrcTimer.getModeElapsedTime() - 3.0;
                        robot.autoClimbTask.autoClimb(
                                null, event, autoChoices.alliance, atDepot ? ClimbSide.DEPOT : ClimbSide.OUTPOST,
                                climbDelay > 0.0 ? climbDelay : 0.0);
                        sm.waitForEvents(State.DONE, event);
                    } else {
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
    } // runCmdTask

} // class CmdDcmpAuto
