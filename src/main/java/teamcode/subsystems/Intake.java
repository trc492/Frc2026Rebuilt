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

import frclib.motor.FrcCANTalonFX;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import frclib.sensor.FrcCANCoder;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.motor.TrcMotor;
import trclib.motor.TrcMotor.PidParams;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

public class Intake extends TrcSubsystem<Intake.ButtonAction, TrcSubsystem.NoAction>
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem. "Toggle" actions run once when the button
     * is pressed, "Set" actions run while it is held.
     */
    public enum ButtonAction
    {
        ToggleIntake,
        SetIntake
    }   //enum ButtonAction

    public static final String SUBSYSTEM_NAME = "Intake";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        public static final String CANBUS_NAME                  = RobotParams.HwConfig.CANBUS_CANIVORE;

        // Intake:
        public static final boolean INTAKE_HAS_ENCODER          = false;
        // Motor Characteristics
        public static final MotorType INTAKE_MOTOR_TYPE         = MotorType.CanTalonFx;
        public static final String INTAKE_MOTOR_NAME            = SUBSYSTEM_NAME + ".IntakeMotor";
        public static final boolean INTAKE_MOTOR_INVERTED       = true;
        public static final int INTAKE_MOTOR_CANID              = RobotParams.HwConfig.CANID_INTAKE_MOTOR;
        public static final double INTAKE_MOTOR_SUPPLY_LIMIT    = 40.0;
        public static final double INTAKE_MOTOR_STATOR_LIMIT    = 100.0;
        public static final boolean INTAKE_FOC_ENABLED          = true;
        // Intake Parameters
        public static final double INTAKE_POWER                 = 0.7;
        public static final double INTAKE_AUTO_POWER            = 0.9;

        // Deployer:
        // PID Parameters
        public static final String DEPLOYER_ENCODER_NAME        = SUBSYSTEM_NAME + ".DeployerEncoder";
        public static final int DEPLOYER_ENCODER_CANID          = RobotParams.HwConfig.CANID_INTAKE_DEPLOYER_ENCODER;
        public static final boolean DEPLOYER_ENCODER_INVERTED   = true;
        public static final double DEPLOYER_ENCODER_ZERO_OFFSET = 0.3;

        public static final double DEPLOYER_PID_KP              = 0.1;
        public static final double DEPLOYER_PID_KI              = 0.0;
        public static final double DEPLOYER_PID_KD              = 0.0;
        public static final double DEPLOYER_PID_KF              = 0.0;
        public static final double DEPLOYER_PID_IZONE           = 0.0;
        public static final double DEPLOYER_PID_TOLERANCE       = 1.0;
        public static final boolean DEPLOYER_SOFTWARE_PID       = false;

        public static final double DEPLOYER_POWER_LIMIT         = 0.5;
        public static final double DEPLOYER_POS_SCALE           = 360.0;
        public static final double DEPLOYER_POS_OFFSET          = 0.0;
        public static final double DEPLOYER_MIN_POS             = 0.0;
        public static final double DEPLOYER_MAX_POS             = 110.0;
        public static final double DEPLOYER_PRESET_TOLERANCE    = 5.0;
        public static final double DEPLOYER_RETRACT_POS         = DEPLOYER_MAX_POS;
        public static final double DEPLOYER_EXTEND_POS          = DEPLOYER_MIN_POS;
        public static final double[] DEPLOYER_POS_PRESETS       = {DEPLOYER_MIN_POS, DEPLOYER_MAX_POS};
    }   //class Params

    private final Robot robot;
    private final FrcCANCoder deployerEncoder;
    private final TrcMotor intake;
    //private final FrcCANCoder deployerEncoder;
    private boolean intakeOn = false;

    // Data log entries (see updateDataLog).
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");

    /**
     * Constructor: Creates an instance of the object.
     */
    public Intake(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, NoAction.class);

        this.robot = robot;

        if (Params.INTAKE_HAS_ENCODER)
        {
            deployerEncoder = new FrcCANCoder(
                Params.DEPLOYER_ENCODER_NAME, Params.DEPLOYER_ENCODER_CANID, Params.CANBUS_NAME);
            deployerEncoder.setAbsoluteRange(true);
            deployerEncoder.setZeroOffset(Params.DEPLOYER_ENCODER_ZERO_OFFSET);
            deployerEncoder.setInverted(Params.DEPLOYER_ENCODER_INVERTED);
        }
        else
        {
            deployerEncoder = null;
        }

        FrcMotorActuator.Params intakeParams = new FrcMotorActuator.Params()
            .setPrimaryMotor(
                Params.INTAKE_MOTOR_NAME, Params.INTAKE_MOTOR_TYPE, Params.INTAKE_MOTOR_INVERTED,
                true, true, Params.INTAKE_MOTOR_CANID, Params.CANBUS_NAME, null);

        if (deployerEncoder != null)
        {
            intakeParams
                .setPositionScaleAndOffset(Params.DEPLOYER_POS_SCALE, Params.DEPLOYER_POS_OFFSET)
                .setPositionPresets(Params.DEPLOYER_PRESET_TOLERANCE, Params.DEPLOYER_POS_PRESETS);
        }

        intake = new FrcMotorActuator(intakeParams).getMotor();
        intake.setStatorCurrentLimit(Params.INTAKE_MOTOR_STATOR_LIMIT);
        intake.setCurrentLimit(Params.INTAKE_MOTOR_SUPPLY_LIMIT, 0.0, 0.0);
        if (intake instanceof FrcCANTalonFX)
        {
            ((FrcCANTalonFX) intake).setFOCEnabled(Params.INTAKE_FOC_ENABLED);
        }

        if (deployerEncoder != null)
        {
            intake.setPositionPidParameters(
                new PidParams()
                    .setPidCoefficients(
                        Params.DEPLOYER_PID_KP, Params.DEPLOYER_PID_KI, Params.DEPLOYER_PID_KD, Params.DEPLOYER_PID_KF,
                        Params.DEPLOYER_PID_IZONE)
                    .setPidControlParams(
                        Params.DEPLOYER_PID_TOLERANCE, Params.DEPLOYER_SOFTWARE_PID),
                        deployerEncoder::getScaledPosition);
        }
    }   //Intake

    public TrcMotor getIntake()
    {
        return intake;
    }   //getIntake

    public void setIntakeEnabled(boolean enabled, double power)
    {
        intakeOn = enabled;
        intake.setPower(enabled? power: 0.0);
        if (robot.ledIndicator != null)
        {
            robot.ledIndicator.setStatusPatternState(LEDIndicator.INTAKE_ON, enabled);
        }
    }   //setIntakeEnabled

    public void setIntakeEnabled(boolean enabled)
    {
        setIntakeEnabled(enabled, enabled? Params.INTAKE_POWER: 0.0);
    }   //setIntakeEnabled

    public boolean isIntakeOn()
    {
        return intakeOn;
    }   //isIntakeOn

    public void retract()
    {
        if (deployerEncoder != null)
        {
            // Stop intake if it's ON.
            setIntakeEnabled(false);
            intake.setPosition(Params.DEPLOYER_RETRACT_POS);
        }
    }   //retract

    public void deploy()
    {
        intake.setPower(0.0, Params.INTAKE_POWER, 1.0);
    }   //deploy

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        intake.cancel();
        // Also remember that it is off.
        setIntakeEnabled(false);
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
        // Intake does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // If we need to retract the deployer in turtle mode, put code here.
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
            case ToggleIntake:
                setIntakeEnabled(!intakeOn);
                break;

            case SetIntake:
                setIntakeEnabled(pressed);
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
    public void subsystemControl(NoAction action, double... inputs)
    {
        // Intake has no analog actions.
    }   //subsystemControl

    /**
     * This method is called to move the tune item if the subsystem owns it. It turns the intake on or off, the next
     * target is a preset position.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.INTAKE_MOTOR_NAME))
        {
            switch (action)
            {
                case GoToTarget:
                    setIntakeEnabled(true);
                    break;

                case NextTargetUp:
                    intake.presetPositionUp(null, Params.DEPLOYER_POWER_LIMIT);
                    break;

                case NextTargetDown:
                    intake.presetPositionDown(null, Params.DEPLOYER_POWER_LIMIT);
                    break;

                case Stop:
                    setIntakeEnabled(false);
                    break;
            }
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
        powerEntry.append(intake.getPower());
        if (slowLoop)
        {
            currentEntry.append(intake.getCurrent());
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
        if (dashboard.getBoolean(Dashboard.DBKEY_INTAKE_SHOW_STATUS, RobotParams.Preferences.showIntakeStatus))
        {
            if (slowLoop)
            {
                dashboard.putNumber(Dashboard.DBKEY_INTAKE_POWER, intake.getPower());
                dashboard.putNumber(Dashboard.DBKEY_INTAKE_CURRENT, intake.getCurrent());
                // dashboard.putString(
                //     Dashboard.DBKEY_DEPLOYER_POS, String.format("%8.6f/%8.6f",
                //     deployerEncoder.getScaledPosition(), deployerEncoder.getRawPosition()));
                dashboard.putNumber(Dashboard.DBKEY_DEPLOYER_TARGET, intake.getPidTarget());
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
        if (tuneItemName.equalsIgnoreCase(Params.INTAKE_MOTOR_NAME))
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.DEPLOYER_PID_KP, Params.DEPLOYER_PID_KI, Params.DEPLOYER_PID_KD,
                        Params.DEPLOYER_PID_KF, Params.DEPLOYER_PID_IZONE)
                    .setPidControlParams(Params.DEPLOYER_PID_TOLERANCE, Params.DEPLOYER_SOFTWARE_PID),
                intake.getPosition(), intake::getPosition, intake::getPidTarget);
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

            if (subsystemName.equalsIgnoreCase(Params.INTAKE_MOTOR_NAME))
            {
                intake.setPositionPidParameters(pidParams, null);
                foundMatch = true;
            }

            if (foundMatch)
            {
                intake.tracer.traceInfo(instanceName, "Tune %s: PidParams=%s", subsystemName, pidParams);
            }
        }
    }   //updateParamsFromDashboard

}   //class Intake
