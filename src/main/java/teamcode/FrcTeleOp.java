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

package teamcode;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import frclib.drivebase.FrcSwerveBase;
import frclib.driverio.FrcChoiceMenu;
import frclib.driverio.FrcXboxController;
import teamcode.DriverProfile.IntakeControlMode;
import teamcode.DriverProfile.JoystickResponseCurve;
import teamcode.autotasks.TaskAutoClimb.ClimbSide;
import teamcode.subsystems.Climber;
import teamcode.subsystems.Shooter;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.dataprocessor.TrcWarpSpace;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.driverio.TrcGameController.DriveMode;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcRobot.RunMode;

/**
 * This class implements the code to run in TeleOp Mode.
 */
public class FrcTeleOp implements TrcRobot.RobotMode
{
    private static final String moduleName = FrcTeleOp.class.getSimpleName();
    protected static final boolean traceButtonEvents = true;

    public static final double DEF_DRIVE_NORMAL_SCALE = 1.0;
    public static final double DEF_DRIVE_SLOW_SCALE = 0.2;
    public static final double DEF_TURN_NORMAL_SCALE = 0.75;
    public static final double DEF_TURN_SLOW_SCALE = 0.2;
    //
    // Global objects.
    //
    protected final Robot robot;
    private final FrcChoiceMenu<DriverProfile> driverProfileMenu;
    private final FrcChoiceMenu<DriveMode> driveModeMenu;
    private DriverProfile driverProfile = DriverProfiles.WYNSTON;
    private double driveSpeedScale;
    private double turnSpeedScale;
    private boolean controlsEnabled = false;
    private boolean xModeActive = false;
    protected boolean driverAltFunc = false;
    protected boolean operatorAltFunc = false;
    // private boolean rumbling = false;
    private double prevPanPower = 0.0;
    private Double prevTiltPower = 0.0;
    private double prevClimbPower = 0.0;
    private boolean prevOperatorAltFunc = false;
    private boolean rTriggerShootPressed = false;
    private boolean leftTriggerIntakePressed = false;
    // The kind of shot that was started, AltFunc may change before the button is released.
    private boolean driverManualShoot = false;
    private boolean operatorManualShoot = false;
    // Locked heading
    private final TrcPidController turnPidCtrl;
    private Double lockedHeading;
    // Shift tracking.
    private char allianceInactiveFirst;
    private Alliance myAlliance;
    private int shiftIndex;
    private Alliance shiftAlliance;
    private boolean rumbling;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object to access all robot hardware and subsystems.
     */
    public FrcTeleOp(Robot robot)
    {
        //
        // Create and initialize global object.
        //
        this.robot = robot;

        DriverProfiles.initializePreferences();
        driverProfileMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_TELEOP_DRIVER_PROFILE);
        for (int i = 0; i < DriverProfiles.ALL.size(); i++)
        {
            DriverProfile profile = DriverProfiles.ALL.get(i);
            DriverProfile configuredProfile = DriverProfiles.loadConfiguredProfile(profile);
            driverProfileMenu.addChoice(
                configuredProfile.getName(), profile, profile == DriverProfiles.WYNSTON,
                i == DriverProfiles.ALL.size() - 1);
        }

        driveModeMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_TELEOP_DRIVE_MODE);
        driveModeMenu.addChoice("Tank", DriveMode.Tank);
        driveModeMenu.addChoice("Holonomic", DriveMode.Holonomic);
        driveModeMenu.addChoice("Arcade", DriveMode.Arcade, true, true);

        driveSpeedScale = robot.dashboard.getNumber(
            Dashboard.DBKEY_TELEOP_DRIVE_NORMAL_SCALE, DEF_DRIVE_NORMAL_SCALE);
        turnSpeedScale = robot.dashboard.getNumber(
            Dashboard.DBKEY_TELEOP_TURN_NORMAL_SCALE, DEF_TURN_NORMAL_SCALE);

        turnPidCtrl = robot.robotBase != null && robot.robotBase.purePursuitDrive != null?
            robot.robotBase.purePursuitDrive.getTurnPidCtrl(): null;
        lockedHeading = null;
    }   //FrcTeleOp

    //
    // Implements TrcRobot.RunMode interface.
    //

    /**
     * This method is called when the teleop mode is about to start. Typically, you put code that will prepare
     * the robot for start of teleop here such as creating and configuring joysticks and other subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(RunMode prevMode, RunMode nextMode)
    {
        String gameMessage = DriverStation.getGameSpecificMessage();
        allianceInactiveFirst = gameMessage != null && gameMessage.length() > 0 ? gameMessage.charAt(0) : ' ';
        myAlliance = FrcAuto.autoChoices.alliance;
        shiftIndex = 0;
        shiftAlliance = null;
        rumbling = false;
        DriverProfile selectedProfile = driverProfileMenu.getCurrentChoiceObject();
        if (selectedProfile == null)
        {
            selectedProfile = DriverProfiles.WYNSTON;
        }
        driverProfile = DriverProfiles.loadConfiguredProfile(selectedProfile);
        applyDriverProfile();
        // In toggle mode, a trigger that is already held doesn't count as a press.
        leftTriggerIntakePressed =
            robot.driverController != null && driverProfile.getIntakeControlMode() == IntakeControlMode.TOGGLE &&
            robot.driverController.getLeftTrigger() >= 0.5;
        //
        // Enabling joysticks.
        //
        setControlsEnabled(true);
        //
        // Initialize subsystems for TeleOp mode if necessary.
        //
        if (robot.robotBase != null)
        {
            xModeActive = false;
        }

        if (RobotParams.Preferences.hybridMode)
        {
            // This makes sure that the autonomous stops running when
            // teleop starts running. If you want the autonomous to
            // continue until interrupted by another command, remove
            // this line or comment it out.
            if (robot.m_autonomousCommand != null)
            {
                robot.m_autonomousCommand.cancel();
            }
        }
    }   //startMode

    /**
     * This method is called when teleop mode is about to end. Typically, you put code that will do clean
     * up here such as disabling joysticks and other subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void stopMode(RunMode prevMode, RunMode nextMode)
    {
        //
        // Disabling joysticks.
        //
        setControlsEnabled(false);
        //
        // Disable subsystems before exiting if necessary.
        //
        if (xModeActive)
        {
            ((FrcSwerveBase) robot.robotBase).setXModeEnabled(moduleName, false);
            xModeActive = false;
        }
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update For example, TeleOp joystick code or status display code can be put here since
     * human responses are considered slow.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @SuppressWarnings("unused")
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        if (slowPeriodicLoop)
        {
            if (controlsEnabled)
            {
                //
                // DriveBase subsystem.
                //
                if (robot.robotBase != null)
                {
                    if (robot.driverController != null)
                    {
                        boolean showDriveBaseStatus = robot.dashboard.getBoolean(
                            Dashboard.DBKEY_TELEOP_SHOW_DRIVE_POWER, RobotParams.Preferences.showDrivePower);
                        double[] driveInputs = robot.driverController.getDriveInputs(
                            driveModeMenu.getCurrentChoiceObject(),
                            driverProfile.getJoystickResponseCurve().isExponential());

                        if (xModeActive &&
                            (driveInputs[0] != 0.0 || driveInputs[1] != 0.0 || driveInputs[2] != 0.0))
                        {
                            // The driver moved a stick: leave X-mode and give the drive base back.
                            ((FrcSwerveBase) robot.robotBase).setXModeEnabled(moduleName, false);
                            xModeActive = false;
                        }
                        // X-mode holds the drive base until the driver moves a stick.
                        if (!xModeActive)
                        {
                            double xPower = driveInputs[0]*driveSpeedScale;
                            double yPower = driveInputs[1]*driveSpeedScale;
                            double turnPower = driveInputs[2]*turnSpeedScale;

                            if (turnPidCtrl != null && lockedHeading != null)
                            {
                                if (turnPower == 0.0)
                                {
                                    double currHeading = robot.robotBase.driveBase.getHeading();
                                    double targetHeading = TrcWarpSpace.getOptimizedTarget(lockedHeading, currHeading, 360.0);

                                    if (Math.abs(targetHeading - currHeading) >
                                        robot.robotInfo.baseParams.turnPidTolerance)
                                    {
                                        turnPower = TrcUtil.clipRange(
                                            turnPidCtrl.calculate(currHeading, targetHeading),
                                            robot.robotInfo.baseParams.turnPowerLimit);
                                        robot.globalTracer.traceDebug(
                                            moduleName,
                                            "currHeading=%f, lockedHeading=%f, targetHeading=%f, turnPower=%f",
                                            currHeading, lockedHeading, targetHeading, turnPower);
                                    }
                                    else
                                    {
                                        // lockedHeading target reached, cancel.
                                        lockedHeading = null;
                                    }
                                }
                                else
                                {
                                    // Driver is rotating the robot, cancel lockedHeading.
                                    lockedHeading = null;
                                }
                            }

                            if (robot.robotBase.driveBase.supportsHolonomicDrive())
                            {
                                Double gyroAngle = robot.robotDriveBase.getTeleopDriveGyroAngle();

                                robot.robotBase.driveBase.holonomicDrive(null, xPower, yPower, turnPower, gyroAngle);
                                if (showDriveBaseStatus)
                                {
                                    robot.dashboard.putString(
                                        Dashboard.DBKEY_TELEOP_DRIVE_POWER,
                                        String.format(
                                            "Holonomic: x=%.2f, y=%.2f, rot=%.2f, gyroAngle=%.2f",
                                            xPower, yPower, turnPower, gyroAngle));
                                }
                            }
                            else
                            {
                                robot.robotBase.driveBase.arcadeDrive(xPower, turnPower);
                                if (showDriveBaseStatus)
                                {
                                    robot.dashboard.putString(
                                        Dashboard.DBKEY_TELEOP_DRIVE_POWER,
                                        String.format(
                                            "Arcade: x=%.2f, rot=%.2f", xPower, turnPower));
                                }
                            }
                        }
                    }
                }
                //
                // Other subsystems.
                //
                if (RobotParams.Preferences.useSubsystems)
                {
                    // Analog control of subsystems. The power is also sent again when AltFunc changes while the
                    // stick is held, or the motor would keep running without position limits.
                    boolean altFuncChanged = operatorAltFunc != prevOperatorAltFunc;
                    prevOperatorAltFunc = operatorAltFunc;
                    if (robot.turret != null)
                    {
                        // Stick right reads positive and turns the turret clockwise (right), which is negative
                        // power since the turret is counter-clockwise positive.
                        double panPower =
                            -robot.operatorController.getRightStickX(true) * Shooter.Params.TURRET_POWER_LIMIT;

                        if (panPower != prevPanPower || panPower != 0.0 && altFuncChanged)
                        {
                            if (operatorAltFunc)
                            {
                                robot.turret.setPower(panPower);
                            }
                            else
                            {
                                robot.turret.setPidPower(
                                    panPower, Shooter.Params.TURRET_POWER_LIMIT, Shooter.Params.TURRET_MIN_POS,
                                    Shooter.Params.TURRET_MAX_POS, true);
                            }
                            prevPanPower = panPower;
                        }
                    }

                    if (robot.leftShooter != null || robot.rightShooter != null)
                    {
                        double tiltPower =
                            robot.operatorController.getLeftStickY(true) * Shooter.Params.TILT_POWER_LIMIT;

                        if (tiltPower != prevTiltPower || tiltPower != 0.0 && altFuncChanged)
                        {
                            if (operatorAltFunc)
                            {
                                if (robot.leftShooter != null)
                                {
                                    robot.leftShooter.tiltMotor.setPower(tiltPower);
                                }

                                if (robot.rightShooter != null)
                                {
                                    robot.rightShooter.tiltMotor.setPower(tiltPower);
                                }
                            }
                            else
                            {
                                if (robot.leftShooter != null)
                                {
                                    robot.leftShooter.tiltMotor.setPidPower(
                                        tiltPower, Shooter.Params.TILT_POWER_LIMIT, Shooter.Params.TILT_MIN_POS,
                                        Shooter.Params.TILT_MAX_POS, true);
                                }

                                if (robot.rightShooter != null)
                                {
                                    robot.rightShooter.tiltMotor.setPidPower(
                                        tiltPower, Shooter.Params.TILT_POWER_LIMIT, Shooter.Params.TILT_MIN_POS,
                                        Shooter.Params.TILT_MAX_POS, true);
                                }
                            }
                            prevTiltPower = tiltPower;
                        }
                    }

                    if (robot.climber != null)
                    {
                        double climbPower =
                            robot.operatorController.getTrigger(true) * Climber.Params.CLIMBER_POWER_LIMIT;

                        if (climbPower != prevClimbPower || climbPower != 0.0 && altFuncChanged)
                        {
                            if (operatorAltFunc)
                            {
                                robot.climber.setPower(climbPower);
                            }
                            else
                            {
                                robot.climber.setPidPower(
                                    climbPower, Climber.Params.CLIMBER_POWER_LIMIT, Climber.Params.CLIMBER_MIN_POS,
                                    Climber.Params.CLIMBER_MAX_POS, true);
                            }
                            prevClimbPower = climbPower;
                        }
                    }

                    if (robot.intakeSubsystem != null)
                    {
                        boolean intakePressed = robot.driverController.getLeftTrigger() >= 0.5;

                        if (driverProfile.getIntakeControlMode() == IntakeControlMode.HOLD)
                        {
                            // Only when the trigger changes, or it would turn off the intake the operator turned on.
                            if (intakePressed != leftTriggerIntakePressed)
                            {
                                robot.globalTracer.traceInfo(
                                    moduleName, intakePressed? ">>>>> Enable Intake.": ">>>>> Disable Intake.");
                                robot.intakeSubsystem.setIntakeEnabled(intakePressed);
                            }
                        }
                        else if (intakePressed && !leftTriggerIntakePressed)
                        {
                            toggleIntake();
                        }
                        leftTriggerIntakePressed = intakePressed;
                    }

                    if (robot.autoShootTask != null)
                    {
                        boolean rTriggerPressed = robot.driverController.getRightTrigger() >= 0.5;
                        if (rTriggerPressed != rTriggerShootPressed)
                        {
                            robot.globalTracer.traceInfo(moduleName, rTriggerPressed ? ">>>>> Starting Auto Shoot" : ">>>>> Canceling Auto Shoot");
                            if (rTriggerPressed)
                            {
                                driverManualShoot = driverAltFunc;
                            }
                            shoot(rTriggerPressed, driverManualShoot);
                            if (rTriggerPressed)
                            {
                                robot.globalTracer.traceInfo(moduleName, ">>>>> Slow Drive");
                                driveSpeedScale = robot.dashboard.getNumber(
                                    Dashboard.DBKEY_TELEOP_DRIVE_SLOW_SCALE, DEF_DRIVE_SLOW_SCALE);
                                turnSpeedScale = robot.dashboard.getNumber(
                                    Dashboard.DBKEY_TELEOP_TURN_SLOW_SCALE, DEF_TURN_SLOW_SCALE);
                            }
                            else
                            {
                                robot.globalTracer.traceInfo(moduleName, ">>>>> Normal Drive");
                                driveSpeedScale = robot.dashboard.getNumber(
                                    Dashboard.DBKEY_TELEOP_DRIVE_NORMAL_SCALE, DEF_DRIVE_NORMAL_SCALE);
                                turnSpeedScale = robot.dashboard.getNumber(
                                    Dashboard.DBKEY_TELEOP_TURN_NORMAL_SCALE, DEF_TURN_NORMAL_SCALE);
                            }
                            rTriggerShootPressed = rTriggerPressed;
                        }
                    }
                }
            }

            if (elapsedTime < RobotParams.Game.TELEOP_PERIOD)
            {
                if (elapsedTime < RobotParams.Game.SHIFTS[shiftIndex])
                {
                    boolean myShift = shiftAlliance == null || shiftAlliance == myAlliance;
                    // While in the current shift, update dashboard with shift time left and which alliance is active.
                    if (allianceInactiveFirst == ' ')
                    {
                        String gameMessage = DriverStation.getGameSpecificMessage();
                        allianceInactiveFirst =
                            gameMessage != null && gameMessage.length() > 0 ? gameMessage.charAt(0) : ' ';
                    }

                    double shiftTimeLeft = RobotParams.Game.SHIFTS[shiftIndex] - elapsedTime;
                    robot.dashboard.putString(
                        Dashboard.DBKEY_TELEOP_SHIFT_TIME_LEFT,
                        String.format("%s: %.3f", shiftIndex == 5? "EndGame": shiftIndex, shiftTimeLeft));
                    robot.dashboard.putBoolean(
                        Dashboard.DBKEY_TELEOP_RED_SHIFT, myShift && myAlliance == Alliance.Red);
                    robot.dashboard.putBoolean(
                        Dashboard.DBKEY_TELEOP_BLUE_SHIFT, myShift && myAlliance == Alliance.Blue);

                    if (!rumbling && !myShift && RobotParams.Preferences.useRumble && robot.driverController != null)
                    {
                        if (elapsedTime > RobotParams.Game.SHIFTS[shiftIndex] - RobotParams.Game.SHIFT_THRESHOLD)
                        {
                            robot.driverController.setRumble(RumbleType.kBothRumble, 1.0, 0.5);
                            robot.operatorController.setRumble(RumbleType.kBothRumble, 1.0, 0.5);
                            rumbling = true;
                        }
                    }
                }
                else if (elapsedTime >= RobotParams.Game.SHIFTS[shiftIndex])
                {
                    // Move to the next shift.
                    rumbling = false;
                    shiftIndex++;
                    if (shiftIndex < RobotParams.Game.SHIFTS.length)
                    {
                        if (shiftIndex == RobotParams.Game.SHIFTS.length - 1)
                        {
                            // End Game period, both alliances are active.
                            shiftAlliance = null;
                        }
                        else if (shiftIndex % 2 == 0)
                        {
                            shiftAlliance = allianceInactiveFirst == 'R'? Alliance.Red: Alliance.Blue;
                        }
                        else
                        {
                            shiftAlliance = allianceInactiveFirst == 'R'? Alliance.Blue: Alliance.Red;
                        }
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Shift[" + shiftIndex + "]: " + shiftAlliance);
                    }
                }
            }
        }
    }   //periodic

    /** Applies the selected driver's preferences at the beginning of TeleOp. */
    private void applyDriverProfile()
    {
        JoystickResponseCurve responseCurve = driverProfile.getJoystickResponseCurve();
        if (robot.driverController != null)
        {
            robot.driverController.setExponent(responseCurve.getExponent());
        }

        if (robot.robotBase != null)
        {
            robot.setDriveOrientation(driverProfile.getDefaultDriveOrientation(), false);
        }

        robot.dashboard.putString(Dashboard.DBKEY_TELEOP_ACTIVE_DRIVER_PROFILE, driverProfile.getName());
        robot.dashboard.putString(
            Dashboard.DBKEY_TELEOP_ACTIVE_DRIVE_ORIENTATION,
            driverProfile.getDefaultDriveOrientation().name());
        robot.dashboard.putString(
            Dashboard.DBKEY_TELEOP_ACTIVE_INTAKE_MODE, driverProfile.getIntakeControlMode().name());
        robot.dashboard.putString(
            Dashboard.DBKEY_TELEOP_ACTIVE_JOYSTICK_CURVE, responseCurve.name());
        robot.globalTracer.traceInfo(
            moduleName, "DriverProfile=%s, orientation=%s, intake=%s, joystickCurve=%s",
            driverProfile.getName(), driverProfile.getDefaultDriveOrientation(), driverProfile.getIntakeControlMode(),
            responseCurve);
    }   //applyDriverProfile

    /**
     * This method enables/disables joystick controls.
     *
     * @param enabled specifies true to enable joystick control, false to disable.
     */
    protected void setControlsEnabled(boolean enabled)
    {
        controlsEnabled = enabled;

        if (robot.driverController != null)
        {
            robot.driverController.setButtonEventHandler(enabled? this::driverControllerButtonEvent: null);
        }

        if (robot.operatorController != null)
        {
            robot.operatorController.setButtonEventHandler(enabled? this::operatorControllerButtonEvent: null);
        }
    }   //setControlsEnabled

    //
    // Implements FrcButtonHandler.
    //

    /**
     * This method is called when a driver controller button event is detected.
     *
     * @param button specifies the button that generated the event.
     * @param pressed specifies true if the button is pressed, false otherwise.
     */
    protected void driverControllerButtonEvent(FrcXboxController.ButtonType button, boolean pressed)
    {
        if (traceButtonEvents)
        {
            robot.globalTracer.traceInfo(moduleName, "##### button=" + button + ", pressed=" + pressed);
        }

        robot.dashboard.displayPrintf(
            15, "DriverController: " + button + "=" + (pressed ? "pressed" : "released"));

        switch (button)
        {
            case A:
                // Toggle Intake
                // if (pressed)
                // {
                //     toggleIntake();
                // }
                break;

            case B:
                // Toggle between field or robot oriented driving.
                if (robot.robotBase != null && pressed)
                {
                    if (driverAltFunc)
                    {
                        if (robot.robotBase.driveBase.getDriveOrientation() != DriveOrientation.Field)
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> Setting Mode to: Field");
                            robot.setDriveOrientation(DriveOrientation.Field, true);
                        }
                        else
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> Setting Mode to: Robot");
                            robot.setDriveOrientation(DriveOrientation.Robot, false);
                        }
                    }
                    else
                    {
                        robot.robotDriveBase.resetFieldForwardHeading();
                        robot.globalTracer.traceInfo(
                            moduleName,
                            ">>>>> Reset field forward heading (poseHeading=" + robot.robotBase.driveBase.getHeading() +
                            ", gyroHeading=" + robot.robotBase.getGyroYaw() +
                            ", driveAngle=" + robot.robotDriveBase.getTeleopDriveGyroAngle() + ")");
                    }
                }
                break;

            case X:
                // X-Mode, alt func = Turtle mode.
                if (pressed)
                {
                    if (driverAltFunc)
                    {
                        if (robot.robotBase instanceof FrcSwerveBase)
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> X Mode");
                            // X-mode takes ownership of the drive base until the driver moves a stick.
                            ((FrcSwerveBase) robot.robotBase).setXModeEnabled(moduleName, true);
                            xModeActive = true;
                        }
                    }
                    else
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Turtle Mode.");
                        robot.turtle();
                    }
                }
                break;

            case Y:
                // shoot(pressed, false);
                // if (pressed)
                // {
                //     driveSpeedScale = robot.dashboard.getNumber(
                //         Dashboard.DBKEY_TELEOP_DRIVE_SLOW_SCALE, DEF_DRIVE_SLOW_SCALE);
                //     turnSpeedScale = robot.dashboard.getNumber(
                //         Dashboard.DBKEY_TELEOP_TURN_SLOW_SCALE, DEF_TURN_SLOW_SCALE);
                // }
                // else
                // {
                //     driveSpeedScale = robot.dashboard.getNumber(
                //         Dashboard.DBKEY_TELEOP_DRIVE_NORMAL_SCALE, DEF_DRIVE_NORMAL_SCALE);
                //     turnSpeedScale = robot.dashboard.getNumber(
                //         Dashboard.DBKEY_TELEOP_TURN_NORMAL_SCALE, DEF_TURN_NORMAL_SCALE);
                // }
                break;

            case LeftBumper:
                driverAltFunc = pressed;
                robot.globalTracer.traceInfo(moduleName, ">>>>> DriverAltFunc=" + driverAltFunc);
                break;

            case RightBumper:
                if (pressed)
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Slow Drive");
                    driveSpeedScale = robot.dashboard.getNumber(
                        Dashboard.DBKEY_TELEOP_DRIVE_SLOW_SCALE, DEF_DRIVE_SLOW_SCALE);
                    turnSpeedScale = robot.dashboard.getNumber(
                        Dashboard.DBKEY_TELEOP_TURN_SLOW_SCALE, DEF_TURN_SLOW_SCALE);
                }
                else
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Normal Drive");
                    driveSpeedScale = robot.dashboard.getNumber(
                        Dashboard.DBKEY_TELEOP_DRIVE_NORMAL_SCALE, DEF_DRIVE_NORMAL_SCALE);
                    turnSpeedScale = robot.dashboard.getNumber(
                        Dashboard.DBKEY_TELEOP_TURN_NORMAL_SCALE, DEF_TURN_NORMAL_SCALE);
                }
                break;

            case DpadUp:
                if (robot.robotBase != null && pressed)
                {
                    lockedHeading = FrcAuto.autoChoices.alliance == Alliance.Blue? 0.0: 180.0;
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Lock heading to " + lockedHeading);
                }
                break;

            case DpadDown:
                if (robot.robotBase != null && pressed)
                {
                    lockedHeading = FrcAuto.autoChoices.alliance == Alliance.Blue? 180.0: 0.0;
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Lock heading to " + lockedHeading);
                }
                break;

            case DpadLeft:
                // Heading is counter-clockwise positive: facing left (from the driver station) is +90 on Blue.
                if (robot.robotBase != null && pressed)
                {
                    lockedHeading = FrcAuto.autoChoices.alliance == Alliance.Blue? 90.0: -90.0;
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Lock heading to " + lockedHeading);
                }
                break;

            case DpadRight:
                if (robot.robotBase != null && pressed)
                {
                    lockedHeading = FrcAuto.autoChoices.alliance == Alliance.Blue? -90.0: 90.0;
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Lock heading to " + lockedHeading);
                }
                break;

            case Back:
                if (pressed)
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Cancel All and Zero Calibrate");
                    robot.cancelAll();
                    robot.zeroCalibrate(null, null);
                }
                break;

            case Start:
                if (robot.shooterSubsystem != null && pressed)
                {
                    if (robot.shooterSubsystem.isGoalTrackingEnabled())
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Disable GoalTracking.");
                        robot.shooterSubsystem.disableGoalTracking();
                    }
                    else
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Enable GoalTracking with pre-spin.");
                        robot.shooterSubsystem.enableGoalTracking(true, false, true, false);
                    }
                }
                break;

            default:
                break;
        }
    }   //driverControllerButtonEvent

    /**
     * This method is called when an operator controller button event is detected.
     *
     * @param button specifies the button that generated the event.
     * @param pressed specifies true if the button is pressed, false otherwise.
     */
    protected void operatorControllerButtonEvent(FrcXboxController.ButtonType button, boolean pressed)
    {
        if (traceButtonEvents)
        {
            robot.globalTracer.traceInfo(moduleName, "##### button=" + button + ", pressed=" + pressed);
        }

        robot.dashboard.displayPrintf(
            15, "OperatorController: " + button + "=" + (pressed ? "pressed" : "released"));

        switch (button)
        {
            case A:
                if(pressed)
                {
                    toggleIntake();
                }
                break;

            case B:
                // Pre-Spin Turret and Shooters.
                if (robot.shooterSubsystem != null && pressed)
                {
                    if (robot.shooterSubsystem.isGoalTrackingEnabled())
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Disable GoalTracking.");
                        robot.shooterSubsystem.disableGoalTracking();
                    }
                    else
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Enable GoalTracking with pre-spin.");
                        robot.shooterSubsystem.enableGoalTracking(true, false, true, false);
                    }
                }
                break;

            case X:
                // Reverse all.
                if (pressed)
                {
                    if (robot.leftShooter != null)
                    {
                        robot.leftShooter.shootMotor1.setPower(-0.2);
                        robot.leftTransfer.setPower(-0.5);
                    }

                    if (robot.rightShooter != null)
                    {
                        robot.rightShooter.shootMotor1.setPower(-0.2);
                        robot.rightTransfer.setPower(-0.5);
                    }

                    if (robot.feeder != null)
                    {
                        robot.feeder.setPower(-0.5);
                    }
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Unjam shooters.");
                }
                else
                {
                    if (robot.leftShooter != null)
                    {
                        robot.leftShooter.cancel();
                        robot.leftTransfer.cancel();
                    }

                    if (robot.rightShooter != null)
                    {
                        robot.rightShooter.cancel();
                        robot.rightTransfer.cancel();
                    }

                    if (robot.feeder != null)
                    {
                        robot.feeder.cancel();
                    }
                }
                break;

            case Y:
                if (pressed)
                {
                    operatorManualShoot = operatorAltFunc;
                }
                shoot(pressed, operatorManualShoot);
                break;

            case LeftBumper:
                operatorAltFunc = pressed;
                robot.globalTracer.traceInfo(moduleName, ">>>>> OperatorAltFunc=" + operatorAltFunc);
                break;

            case RightBumper:
                if (pressed)
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Turtle Mode.");
                    robot.turtle();
                }
                break;

            case DpadUp:
                if (robot.climber != null && pressed)
                {
                    if (operatorAltFunc)
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Auto climbing on depot side.");
                        robot.autoClimbTask.autoClimb(
                            null, null, FrcAuto.autoChoices.alliance, ClimbSide.DEPOT, 0.0);
                    }
                    else
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Extend climber.");
                        robot.climber.setPosition(
                            Climber.Params.CLIMBER_EXTEND_POS, true, Climber.Params.CLIMBER_POWER_LIMIT);
                    }
                }
                break;

            case DpadDown:
                if (robot.climber != null && pressed)
                {
                    if (operatorAltFunc)
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Auto climbing on outpost side.");
                        robot.autoClimbTask.autoClimb(
                            null, null, FrcAuto.autoChoices.alliance, ClimbSide.OUTPOST, 0.0);
                    }
                    else
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Retract climber.");
                        robot.climber.setPosition(
                            Climber.Params.CLIMBER_RETRACT_POS, true, Climber.Params.CLIMBER_POWER_LIMIT);
                    }
                }
                break;

            case DpadLeft:
                // Reverse Feeder, alt func = forward Feeder
                if (robot.feeder != null)
                {
                    if (pressed)
                    {
                        double feederPower =
                            operatorAltFunc? Shooter.Params.FEEDER_FORWARD_POWER: Shooter.Params.FEEDER_REVERSE_POWER;
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Set feeder power to " + feederPower);
                        robot.feeder.setPower(feederPower);
                    }
                    else
                    {
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Stop feeder.");
                        robot.feeder.cancel();
                    }
                }
                break;

            case DpadRight:
                // Reverse Transfers, alt func = forward Transfers
                if (pressed)
                {
                    if (robot.leftTransfer != null)
                    {
                        if (!operatorAltFunc)
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> Left Transfer intake.");
                            robot.leftTransfer.intake(Shooter.Params.TRANSFER_INTAKE_POWER);
                        }
                        else
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> Left Transfer eject.");
                            robot.leftTransfer.eject(Shooter.Params.TRANSFER_EJECT_POWER);
                        }
                    }

                    if (robot.rightTransfer != null)
                    {
                        if (!operatorAltFunc)
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> Right Transfer intake.");
                            robot.rightTransfer.intake(Shooter.Params.TRANSFER_INTAKE_POWER);
                        }
                        else
                        {
                            robot.globalTracer.traceInfo(moduleName, ">>>>> Right Transfer eject.");
                            robot.rightTransfer.eject(Shooter.Params.TRANSFER_EJECT_POWER);
                        }
                    }
                }
                else
                {
                    if (robot.leftTransfer != null) robot.leftTransfer.cancel();
                    if (robot.rightTransfer != null) robot.rightTransfer.cancel(); 
                }
                break;

            case Back:
                if (pressed)
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Cancel All and Zero Calibrate");
                    robot.cancelAll();
                    robot.zeroCalibrate(null, null);
                }
                break;

            case Start:
                if (pressed)
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Cancel All");
                    robot.cancelAll();
                }
                break;

            default:
                break;
        }
    }   //operatorControllerButtonEvent

    private void toggleIntake()
    {
        if (robot.intakeSubsystem != null)
        {
            robot.globalTracer.traceInfo(moduleName, ">>>>> Toggle Intake.");
            // setIntakeEnabled does trace logging, don't need to do it here.
            robot.intakeSubsystem.setIntakeEnabled(!robot.intakeSubsystem.isIntakeOn());
        }
    }   //toggleIntake

    private void shoot(boolean pressed, boolean altFunc)
    {
        if (!altFunc)
        {
            if (robot.autoShootTask != null)
            {
                if (pressed && !robot.autoShootTask.isActive())
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Start Auto Shoot.");
                    //robot.intakeSubsystem.setIntakeEnabled(true);
                    robot.autoShootTask.autoShoot(
                        null, null, false, false, robot.shooterSubsystem.isGoalTrackingEnabled());
                }
                else
                {
                    robot.globalTracer.traceInfo(moduleName, ">>>>> Stop Auto Shoot.");
                    //robot.intakeSubsystem.setIntakeEnabled(false);
                    robot.autoShootTask.cancel();
                    robot.shooterSubsystem.resetState();
                }
            } 
        }
        else if (robot.shooterSubsystem != null)
        {
            if (pressed)
            {
                robot.globalTracer.traceInfo(moduleName, ">>>>> Start Manual Shoot.");
                robot.shooterSubsystem.shootAt(Shooter.hubShootParamsTable, Shooter.HUB_SHOOT_POINT, false);
            }
            else
            {
                robot.globalTracer.traceInfo(moduleName, ">>>>> Stop Manual Shoot.");
                robot.shooterSubsystem.cancel();
            }
        }
    }   //shoot

}   //class FrcTeleOp
