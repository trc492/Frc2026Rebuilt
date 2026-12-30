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

 package teamcode.subsystems;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import teamcode.Dashboard;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.autotasks.TaskAutoClimb.ClimbSide;
import trclib.command.CmdMechanismCharacterization;
import trclib.motor.TrcMotor;
import trclib.motor.TrcMotor.PidParams;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

public class Climber extends TrcSubsystem<Climber.ButtonAction, Climber.AnalogAction>
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem. "Set" actions run while the button is held,
     * the others run once when it is pressed.
     */
    public enum ButtonAction
    {
        Extend,
        Retract,
        AutoClimbDepot,
        AutoClimbOutpost,
        // Move the climber without position limits.
        SetManualOverride
    }   //enum ButtonAction

    /**
     * This enum specifies what the analog controls of a gamepad can do with this subsystem.
     */
    public enum AnalogAction
    {
        // Input: climber power, positive extends it.
        Climb
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "Climber";
    private static final boolean NEED_ZERO_CAL = true;

    public static final class Params
    {

        // Motor Characteristics
        public static final MotorType CLIMBER_MOTOR_TYPE        = MotorType.CanSparkMax;
        public static final SparkMaxMotorParams CLIMBER_SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final String CLIMBER_MOTOR_NAME           = SUBSYSTEM_NAME + ".Motor";
        public static final boolean CLIMBER_MOTOR_INVERTED      = false;
        public static final int CLIMBER_MOTOR_CANID             = RobotParams.HwConfig.CANID_CLIMBER_MOTOR;
        public static final boolean CLIMBER_LOWER_LIMITSW_INVERTED = false;
        // PID Parameters (TODO: Do we have a separate PID for climbing?)
        public static final double CLIMBER_MOTOR_PID_KP         = 0.5;
        public static final double CLIMBER_MOTOR_PID_KI         = 0.0;
        public static final double CLIMBER_MOTOR_PID_KD         = 0.0;
        public static final double CLIMBER_MOTOR_PID_KF         = 0.0;
        public static final double CLIMBER_MOTOR_PID_IZONE      = 0.0;
        public static final double CLIMBER_PID_TOLERANCE        = 1.0;
        public static final boolean CLIMBER_SOFTWARE_PID_ENABLED= false;
        // Position Scales
        public static final double CLIMBER_GEAR_RATIO           = 25.0;
        public static final double CLIMBER_INCHES_PER_COUNT     = (26.125-18.125) / 104.7399;
        public static final double CLIMBER_POS_OFFSET           = 18.125;
        public static final double CLIMBER_POWER_LIMIT          = 0.5;
        public static final double CLIMBER_MIN_POS              = CLIMBER_POS_OFFSET;
        public static final double CLIMBER_MAX_POS              = 26.5;
        public static final double CLIMBER_POS_PRESET_TOLERANCE = 5.0;
        public static final double CLIMBER_RETRACT_POS          = CLIMBER_MIN_POS;
        public static final double CLIMBER_EXTEND_POS           = 25.4;
        public static final double[] CLIMBER_POS_PRESETS        = {CLIMBER_RETRACT_POS, CLIMBER_EXTEND_POS};
        // Zero calibration
        public static final double CLIMBER_ZERO_CAL_POWER       = -0.15;
        public static final double CLIMBER_ZERO_CAL_TIMEOUT     = 10.0;
        public static final double CLIMBER_STALL_MIN_POWER      = Math.abs(CLIMBER_ZERO_CAL_POWER) * 0.9;
        public static final double CLIMBER_STALL_TOLERANCE      = 0.5 / 14.28;
        public static final double CLIMBER_STALL_TIMEOUT        = 0.08;
        public static final double CLIMBER_STALL_RESET_TIMEOUT  = 0.0;
    }   //class Params

    private final Robot robot;
    private final TrcMotor climber;
    private boolean manualOverride = false;
    // Last power sent by subsystemControl, and whether it was sent without position limits.
    private double prevPower = 0.0;
    private boolean prevOverride = false;

    // Data log entries (see updateDataLog).
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "in");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "in");

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object.
     */
    public Climber(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);

        this.robot = robot;

        FrcMotorActuator.Params climberMotorParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.CLIMBER_MOTOR_NAME, Params.CLIMBER_MOTOR_TYPE, Params.CLIMBER_MOTOR_INVERTED, true, true,
                Params.CLIMBER_MOTOR_CANID, null, Params.CLIMBER_SPARKMAX_PARAMS)
            .setPositionScaleAndOffset(Params.CLIMBER_INCHES_PER_COUNT, Params.CLIMBER_POS_OFFSET);
        climber = new FrcMotorActuator(climberMotorParams).getMotor();
        // Limit switch is connected to motor controller.
        // climber.enableLowerLimitSwitch(!Params.CLIMBER_LOWER_LIMITSW_INVERTED);
        climber.setPositionPidParameters(
            new PidParams()
                .setPidCoefficients(
                    Params.CLIMBER_MOTOR_PID_KP, Params.CLIMBER_MOTOR_PID_KI, Params.CLIMBER_MOTOR_PID_KD,
                    Params.CLIMBER_MOTOR_PID_KF, Params.CLIMBER_MOTOR_PID_IZONE)
                .setPidControlParams(Params.CLIMBER_PID_TOLERANCE, false), null);
        climber.setStallProtection(
            Params.CLIMBER_STALL_MIN_POWER, Params.CLIMBER_STALL_TOLERANCE, Params.CLIMBER_STALL_TIMEOUT,
            Params.CLIMBER_STALL_RESET_TIMEOUT);
        addCharacterization(
            Params.CLIMBER_MOTOR_NAME, climber,
            CmdMechanismCharacterization.Params.forElevator(Params.CLIMBER_MIN_POS, Params.CLIMBER_MAX_POS)
                .setMaxPower(Params.CLIMBER_POWER_LIMIT));
    }   //Climber

    public TrcMotor getClimber()
    {
        return climber;
    }   //getClimber

    public void deploy()
    {
        climber.setPosition(Params.CLIMBER_EXTEND_POS);
    }   //deploy

    public void climb()
    {
        climber.setPosition(Params.CLIMBER_RETRACT_POS);
    }   //climb

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        climber.cancel();
    }   //cancel

   /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        climber.zeroCalibrate(owner, Params.CLIMBER_ZERO_CAL_POWER, completionEvent, Params.CLIMBER_ZERO_CAL_TIMEOUT);
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        climber.setPosition(Params.CLIMBER_RETRACT_POS);
    }   //resetState

    /**
     * This method performs a button action.
     *
     * @param action specifies the button action to perform.
     * @param pressed specifies true to start the action, false to end it.
     */
    @Override
    public void subsystemAction(ButtonAction action, boolean pressed)
    {
        switch (action)
        {
            case Extend:
                climber.setPosition(Params.CLIMBER_EXTEND_POS, true, Params.CLIMBER_POWER_LIMIT);
                break;

            case Retract:
                climber.setPosition(Params.CLIMBER_RETRACT_POS, true, Params.CLIMBER_POWER_LIMIT);
                break;

            case AutoClimbDepot:
            case AutoClimbOutpost:
                if (robot.autoClimbTask != null)
                {
                    robot.autoClimbTask.autoClimb(
                        null, null, FrcAuto.autoChoices.alliance,
                        action == ButtonAction.AutoClimbDepot? ClimbSide.DEPOT: ClimbSide.OUTPOST, 0.0);
                }
                break;

            case SetManualOverride:
                manualOverride = pressed;
                break;
        }
    }   //subsystemAction

    /**
     * This method performs an analog action.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    @Override
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        double power = inputs[0]*Params.CLIMBER_POWER_LIMIT;

        // Also send it again when the manual override changes while the control is held, or the motor would keep
        // running without position limits.
        if (power != prevPower || power != 0.0 && manualOverride != prevOverride)
        {
            if (manualOverride)
            {
                climber.setPower(power);
            }
            else
            {
                climber.setPidPower(
                    power, Params.CLIMBER_POWER_LIMIT, Params.CLIMBER_MIN_POS, Params.CLIMBER_MAX_POS, true);
            }
            prevPower = power;
            prevOverride = manualOverride;
        }
    }   //subsystemControl

    /**
     * This method is called to move the tune item if the subsystem owns it: to the tune target, or all the way up or
     * down.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.CLIMBER_MOTOR_NAME))
        {
            if (action == TuneAction.NextTargetUp || action == TuneAction.NextTargetDown)
            {
                dashboard.putNumber(
                    DBKEY_TUNE_TARGET,
                    action == TuneAction.NextTargetUp? Params.CLIMBER_EXTEND_POS: Params.CLIMBER_RETRACT_POS);
                action = TuneAction.GoToTarget;
            }
            tunePositionMotor(
                action, climber, Params.CLIMBER_MIN_POS, Params.CLIMBER_MAX_POS, Params.CLIMBER_POWER_LIMIT);
        }
    }   //tuneSubsystem

    /**
     * This method is called to publish the NetworkTable entries for the subsystem to the Dashboard at Subsystem
     * construction time.
     */
    @Override
    public void publishToDashboard()
    {
        // The subsystem puts its status entries in updateStatus.
    }   //publishToDashboard

    /**
     * This method appends the subsystem state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(climber.getPower());
        posEntry.append(climber.getPosition());
        targetEntry.append(climber.getPidTarget());
        if (slowLoop)
        {
            currentEntry.append(climber.getCurrent());
        }
    }   //updateDataLog

    /**
     * This method update the dashboard with the subsystem status.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (dashboard.getBoolean(Dashboard.DBKEY_CLIMBER_SHOW_STATUS, RobotParams.Preferences.showClimberStatus))
        {
            if (slowLoop)
            {
                dashboard.putNumber(Dashboard.DBKEY_CLIMBER_POWER, climber.getPower());
                dashboard.putNumber(Dashboard.DBKEY_CLIMBER_CURRENT, climber.getCurrent());
                dashboard.putNumber(Dashboard.DBKEY_CLIMBER_POS, climber.getPosition());
                dashboard.putNumber(Dashboard.DBKEY_CLIMBER_TARGET, climber.getPidTarget());
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard if the subsystem owns
     * it. The target of a motor with position control is where it is, so it doesn't move before the target is changed.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.CLIMBER_MOTOR_NAME))
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.CLIMBER_MOTOR_PID_KP, Params.CLIMBER_MOTOR_PID_KI, Params.CLIMBER_MOTOR_PID_KD,
                        Params.CLIMBER_MOTOR_PID_KF, Params.CLIMBER_MOTOR_PID_IZONE)
                    .setPidControlParams(Params.CLIMBER_PID_TOLERANCE, Params.CLIMBER_SOFTWARE_PID_ENABLED),
                climber.getPosition(), climber::getPosition, climber::getPidTarget);
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item if the subsystem owns it.
     *
     * @param subsystemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String subsystemName)
    {
        if (subsystemName != null && !subsystemName.isEmpty())
        {
            TrcMotor.PidParams pidParams = getTuneParams();
            boolean foundMatch = false;

            if (subsystemName.equalsIgnoreCase(Params.CLIMBER_MOTOR_NAME))
            {
                climber.setPositionPidParameters(pidParams, null);
                applyTuneProfile(climber);
                foundMatch = true;
            }

            if (foundMatch)
            {
                climber.tracer.traceInfo(instanceName, "Tune %s: PidParams=%s", subsystemName, pidParams);
            }
        }
    }   //updateParamsFromDashboard

}   //class Climber
