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

import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;

import frclib.motor.FrcCANSparkMax.SparkMaxMotorParams;
import frclib.motor.FrcCANTalonFX;
import frclib.motor.FrcMotorActuator;
import frclib.motor.FrcMotorActuator.MotorType;
import frclib.subsystem.FrcRollerIntake;
import frclib.subsystem.FrcShooter;
import teamcode.Dashboard;
import teamcode.FrcAuto;
import teamcode.FrcAuto.AutoStartPos;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.command.CmdMechanismCharacterization;
import trclib.dataprocessor.TrcLookupTable;
import trclib.dataprocessor.TrcLookupTable.Interpolation;
import trclib.motor.TrcMotor;
import trclib.motor.TrcMotor.PidParams;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.sensor.TrcTriggerThresholdRange;
import trclib.sensor.TrcTriggerThresholdZones;
import trclib.sensor.TrcTrigger.TriggerMode;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcRollerIntake.TriggerAction;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcShooter.AimInfo;
import trclib.subsystem.TrcShooter.TargetInfo;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcTimer;

public class Shooter extends TrcSubsystem<Shooter.ButtonAction, Shooter.AnalogAction> implements Mechanism
{
    /**
     * This enum specifies what a gamepad button can do with this subsystem. "Toggle" actions run once when the button
     * is pressed, "Set" actions run while it is held.
     */
    public enum ButtonAction
    {
        // Goal tracking with pre-spin.
        ToggleGoalTracking,
        SetAutoShoot,
        // Shoot from the hub shoot point without goal tracking.
        SetManualShoot,
        // Feed the shooters with the feeder and the transfers.
        SetManualFeed,
        // Run the feeder, the transfers and the shooters backward.
        SetUnjam,
        SetFeederForward,
        SetFeederReverse,
        SetTransferIntake,
        SetTransferEject
    }   //enum ButtonAction

    /**
     * This enum specifies what the analog controls of a gamepad can do with this subsystem.
     */
    public enum AnalogAction
    {
        // Input: turret power, positive turns it counter-clockwise (left). Uses PID control.
        Pan,
        // Same as Pan without PID control.
        ManualPan,
        // Input: tilt power, positive tilts up. Uses PID control.
        Tilt,
        // Same as Tilt without PID control.
        ManualTilt
    }   //enum AnalogAction

    public static final String SUBSYSTEM_NAME = "Shooter";
    private static final boolean NEED_ZERO_CAL = true;
    private static Double enteredShadowZoneLTransfer = null;
    private static Double enteredShadowZoneRTransfer = null;
    private static Double enteredShadowZoneFeeder = null;


    public static final String HUB_SHOOT_POINT = "HubShootPoint";
    public static final String TOWER_SHOOT_POINT = "TowerShootPoint";

    public static final TrcLookupTable.Region[] hubRegions =
    {
        new TrcLookupTable.Region(0.0, new double[][] {
            // RPM (Quadratic Regression)
            {3061.92096, 16.65699, -0.0183275}, 
            // {3061.92096+150.0, 16.65699, -0.0183275},
            // Hood Angle (Linear Regression)
            {13.21594, 0.0844735},
            // Time of Flight (Cubic Regression),
            {-0.127034, 0.0246883, -0.000151413, 0.000000308358}
            // {-0.127034-0.2, 0.0246883, -0.000151413, 0.000000308358}
        })
    };

    public static final TrcLookupTable.Region[] passbackRegions =
    {
        new TrcLookupTable.Region(0.0, new double[][] {
            // RPM (Linear)
            {1455.43247, 14.79514}, 
            // Hood Angle (Constant)
            {40.0},
            // Time of Flight (Constant),
            {1.0}
        })
    };

    public static final TrcLookupTable hubShootParamsTable = new TrcLookupTable()
        //        name,                 distance,   region,             ShooterVel, HoodAngle,  Tof
        .addEntry(HUB_SHOOT_POINT,      56.0,       hubRegions[0],      4100.0,     18.0,       (0.95-0.11)) // Changed for manual shoot, original was 3950
        .addEntry(null,                 80.0,       hubRegions[0],      4250.0,     20.0,       (2.32-1.29))
        .addEntry(null,                 104.0,      hubRegions[0],      4600.0,     22.0,       (3.235-2.10))
        .addEntry(null,                 128.0,      hubRegions[0],      4900.0,     24.0,       (4.45-3.23))
        .addEntry(null,                 152.0,      hubRegions[0],      5200.0,     26.0,       (4.17-2.94))
        .addEntry(null,                 176.0,      hubRegions[0],      5400.0,     28.0,       (14.58-13.415))
        .addEntry(null,                 200.0,      hubRegions[0],      5650.0,     30.0,       (12.09-10.845))
        .addEntry(null,                 220.0,      hubRegions[0],      5850.0,     32.0,       (5.935-4.68));

    public static final TrcLookupTable passbackShootParamsTable = new TrcLookupTable()
        //        name,                 distance,   region,             ShooterVel, HoodAngle,  Tof
        .addEntry(null,                 190.0,      passbackRegions[0], 4300.0,     45.0,       (0.95-0.11))
        .addEntry(null,                 230.0,      passbackRegions[0], 4800.0,     45.0,       (4.17-2.94))
        .addEntry(null,                 283.0,      passbackRegions[0], 5500.0,     45.0,       (14.58-13.415))
        .addEntry(null,                 352.0,      passbackRegions[0], 7000.0,     45.0,       (12.09-10.845))
        .addEntry(null,                 420.0,      passbackRegions[0], 7500.0,     45.0,       (5.935-4.68));

    public static final class Params
    {
        public static final String CANBUS_NAME                  = RobotParams.HwConfig.CANBUS_CANIVORE;
        public static final boolean SHOOTER_HAS_TILT            = true;
        public static final boolean SHOOTER_HAS_TRANSFER        = true;
        public static final boolean HAS_TURRET                  = true;
        public static final boolean HAS_FEEDER                  = true;

        // Common Shooter Motor Characteristics
        public static final MotorType SHOOTER_MOTOR_TYPE        = MotorType.CanTalonFx;
        public static final boolean SHOOTER_FOC_ENABLED         = true;
        public static final double SHOOTER_MOTOR_GEAR_RATIO     = 26.0/42.0;    // Load/Motor
        public static final double SHOOTER_MOTOR_REV_PER_COUNT  = 1.0/SHOOTER_MOTOR_GEAR_RATIO;
        public static final double SHOOTER_MOTOR_MAX_VEL        = 6000.0;
        public static final double SHOOTER_PID_TOLERANCE_RPM    = 100.0;
        public static final boolean SHOOTER_SOFTWARE_PID_ENABLED= false;
        public static final double SHOOTER_MOTOR_OFF_DELAY      = 0.5;         // in sec
        public static final double SHOOTER_VEL_TRIGGER_THRESHOLD= 350.0;       // in RPM
        public static final double SHOOTER_VEL_TRIGGER_SETTLING = 0.0;
        public static final double SHOOTER_VEL_TRIGGER_TIMEOUT  = 1.5;
        public static final double SHOOTER_RPM_CONFLICT_ZONE_ADJ= 0.0;
        public static final double SHOOTER_READY_TIMEOUT        = 1.0;          // in sec
        public static final double SHOOTER_EXIT_DELAY           = 0.0;
        // Left Shooter Motor Characteristics
        public static final String LSHOOTER_PRIMARY_MOTOR_NAME  = SUBSYSTEM_NAME + ".LeftPrimaryMotor";
        public static final boolean LSHOOTER_PRIMARY_MOTOR_INVERTED = false;
        public static final int LSHOOTER_PRIMARY_MOTOR_CANID    = RobotParams.HwConfig.CANID_LSHOOTER_PRIMARY_MOTOR;
        public static final String LSHOOTER_FOLLOWER_MOTOR_NAME = SUBSYSTEM_NAME + ".LeftFollowerMotor";
        public static final boolean LSHOOTER_FOLLOWER_MOTOR_INVERTED = false;
        public static final int LSHOOTER_FOLLOWER_MOTOR_CANID   = RobotParams.HwConfig.CANID_LSHOOTER_FOLLOWER_MOTOR;
        public static final double LSHOOTER_MOTOR_PID_KP        = 0.28;
        public static final double LSHOOTER_MOTOR_PID_KI        = 0.0;
        public static final double LSHOOTER_MOTOR_PID_KD        = 0.0;
        public static final double LSHOOTER_MOTOR_PID_KF        = 0.0;
        public static final double LSHOOTER_MOTOR_PID_IZONE     = 0.0;          // in RPS
        public static final double LSHOOTER_MOTOR_FF_KS         = 0.297;
        public static final double LSHOOTER_MOTOR_FF_KV         = 0.1;
        public static final double LSHOOTER_MOTOR_FF_KA         = 0.0;
        // Right Shooter Motor Characteristics
        public static final String RSHOOTER_PRIMARY_MOTOR_NAME  = SUBSYSTEM_NAME + ".RightPrimaryMotor";
        public static final boolean RSHOOTER_PRIMARY_MOTOR_INVERTED = false;
        public static final int RSHOOTER_PRIMARY_MOTOR_CANID    = RobotParams.HwConfig.CANID_RSHOOTER_PRIMARY_MOTOR;
        public static final String RSHOOTER_FOLLOWER_MOTOR_NAME = SUBSYSTEM_NAME + ".RightFollowerMotor";
        public static final boolean RSHOOTER_FOLLOWER_MOTOR_INVERTED = false;
        public static final int RSHOOTER_FOLLOWER_MOTOR_CANID   = RobotParams.HwConfig.CANID_RSHOOTER_FOLLOWER_MOTOR;
        public static final double RSHOOTER_MOTOR_PID_KP        = 0.28;
        public static final double RSHOOTER_MOTOR_PID_KI        = 0.0;
        public static final double RSHOOTER_MOTOR_PID_KD        = 0.0;
        public static final double RSHOOTER_MOTOR_PID_KF        = 0.0;
        public static final double RSHOOTER_MOTOR_PID_IZONE     = 0.0;          // in RPS
        public static final double RSHOOTER_MOTOR_FF_KS         = 0.297;
        public static final double RSHOOTER_MOTOR_FF_KV         = 0.1;
        public static final double RSHOOTER_MOTOR_FF_KA         = 0.0;

        // Common Tilt Motor Characteristics
        public static final MotorType TILT_MOTOR_TYPE           = MotorType.CanSparkMax;
        public static final SparkMaxMotorParams TILT_SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final double TILT_MOTOR_GEAR_RATIO        = 216.84782608695652173913043478261;    // Load/Motor
        public static final double TILT_MOTOR_DEG_PER_COUNT     = 360.0/TILT_MOTOR_GEAR_RATIO;
        public static final double TILT_PID_TOLERANCE           = 1.0;
        public static final boolean TILT_SOFTWARE_PID_ENABLED   = false;
        public static final double TILT_POWER_LIMIT             = 0.35;
        public static final double TILT_POS_OFFSET              = 16.0;
        public static final double TILT_MIN_POS                 = 17.0;
        public static final double TILT_MAX_POS                 = 47.0;
        public static final double TILT_POS_PRESET_TOLERANCE    = 2.0;
        public static final double[] TILT_POS_PRESETS           = {TILT_MIN_POS, 30.0, 35.0, 40.0, TILT_MAX_POS};
        public static final double TILT_ZERO_CAL_POWER          = -0.075;
        public static final double TILT_ZERO_CAL_TIMEOUT        = 3.0;
        public static final double TILT_STALL_MIN_POWER         = Math.abs(TILT_ZERO_CAL_POWER);
        public static final double TILT_STALL_TOLERANCE         = 0.1;
        public static final double TILT_STALL_TIMEOUT           = 0.1;
        public static final double TILT_STALL_RESET_TIMEOUT     = 0.0;
        public static final double TILT_CURRENT_LIMIT           = 20.0;
        // Left Tilt Motor Characteristics
        public static final String LTILT_MOTOR_NAME             = SUBSYSTEM_NAME + ".LeftTiltMotor";
        public static final boolean LTILT_MOTOR_INVERTED        = true;
        public static final int LTILT_MOTOR_CANID               = RobotParams.HwConfig.CANID_LSHOOTER_TILT_MOTOR;
        public static final double LTILT_MOTOR_PID_KP           = 0.3;
        public static final double LTILT_MOTOR_PID_KI           = 0.0;
        public static final double LTILT_MOTOR_PID_KD           = 0.0;
        public static final double LTILT_MOTOR_PID_KF           = 0.0;
        public static final double LTILT_MOTOR_PID_IZONE        = 0.0;
        // Right Tilt Motor Characteristics
        public static final String RTILT_MOTOR_NAME             = SUBSYSTEM_NAME + ".RightTiltMotor";
        public static final boolean RTILT_MOTOR_INVERTED        = true;
        public static final int RTILT_MOTOR_CANID               = RobotParams.HwConfig.CANID_RSHOOTER_TILT_MOTOR;
        public static final double RTILT_MOTOR_PID_KP           = 0.3;
        public static final double RTILT_MOTOR_PID_KI           = 0.0;
        public static final double RTILT_MOTOR_PID_KD           = 0.0;
        public static final double RTILT_MOTOR_PID_KF           = 0.0;
        public static final double RTILT_MOTOR_PID_IZONE        = 0.0;

        // Common Turret Motor Characteristics
        public static final boolean TURRET_HAS_ABS_ENC          = true;
        // True to use the absolute encoder only once, to sync the encoder of the motor to it.
        public static final boolean TURRET_SYNC_MOTOR_ENC       = false;
        // public static final double TURRET_MOTOR_GEAR_RATIO      = 0.92237430460894509389916604972163*(60.0*130.0/40.0)*2.0; // Load/Motor
        // public static final double TURRET_MOTOR_DEG_PER_COUNT   = 360.0/TURRET_MOTOR_GEAR_RATIO;
        public static final double TURRET_MOTOR_DEG_PER_COUNT   = 1.9887;
        // Turret angle per rotation of the encoder in use: the absolute encoder or the one of the motor.
        public static final double TURRET_ENC_DEG_PER_ROTATION  =
            TURRET_HAS_ABS_ENC && !TURRET_SYNC_MOTOR_ENC? 360.0: TURRET_MOTOR_DEG_PER_COUNT;
        public static final MotorType TURRET_MOTOR_TYPE         = MotorType.CanSparkMax;
        public static final SparkMaxMotorParams TURRET_SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final String TURRET_MOTOR_NAME            = SUBSYSTEM_NAME + ".TurretMotor";
        public static final boolean TURRET_MOTOR_INVERTED       = true;     // pan counter-clockwise positive
        public static final int TURRET_MOTOR_CANID              = RobotParams.HwConfig.CANID_TURRET_MOTOR;
        // The SPARK MAX PID works in rotations of the encoder in use.
        public static final double TURRET_MOTOR_PID_KP          = 0.045*TURRET_ENC_DEG_PER_ROTATION;
        public static final double TURRET_MOTOR_PID_KI          = 0.0;  
        public static final double TURRET_MOTOR_PID_KD          = 0.0;  
        public static final double TURRET_MOTOR_PID_KF          = 0.0;  
        public static final double TURRET_MOTOR_PID_IZONE       = 0.0;
        public static final double TURRET_PID_TOLERANCE         = 3.0;
        // The turret is ready to shoot after it was on target for this long. While the robot moves, it may just be
        // passing its target.
        public static final double TURRET_SETTLING_TIME         = 0.2;          // in seconds
        public static final double TURRET_PID_SETTLING          = 0.0;
        public static final boolean TURRET_SOFTWARE_PID_ENABLED = false;
        public static final double TURRET_POWER_LIMIT           = 1.0;
        public static final double TURRET_POS_OFFSET            = -180.0;
        public static final double TURRET_ENC_RANGE_LOWER       = -180.0;
        public static final double TURRET_ENC_RANGE_UPPER       = 180.0;
        public static final double TURRET_X_OFFSET              = -6.0;         // inches from robot center
        public static final double TURRET_Y_OFFSET              = 0.0;
        // Physical Range: -180.0 to 172.0
        public static final double TURRET_FORBIDDEN_ZONE_WIDTH  = 8.0;
        public static final double TURRET_FORBIDDEN_MAX_POS     = 180.0 - TURRET_FORBIDDEN_ZONE_WIDTH/2.0;
        public static final double TURRET_MIN_POS               = -178.0;
        public static final double TURRET_MAX_POS               = 170.0;
        public static final double TURRET_CONFLICT_ZONE_LOW     = 60.0;
        public static final double TURRET_CONFLICT_ZONE_HIGH    = 120.0;
        public static final double TURRET_POS_PRESET_TOLERANCE  = 5.0;
        public static final double[] TURRET_POS_PRESETS         =
            {TURRET_MIN_POS, -135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0, TURRET_MAX_POS};
        public static final double TURRET_ZERO_CAL_POWER        = -0.5;
        public static final double TURRET_ZERO_CAL_TIMEOUT      = 6.0;
        public static final double TURRET_STALL_MIN_POWER       = Math.abs(TURRET_ZERO_CAL_POWER) * 0.9;
        public static final double TURRET_STALL_TOLERANCE       = 2.0;          // in degrees
        public static final double TURRET_STALL_TIMEOUT         = 0.1;
        public static final double TURRET_STALL_RESET_TIMEOUT   = 0.5;
        public static final double TURRET_CURRENT_LIMIT         = 20.0;

        public static final boolean TURRET_ABS_ENC_INVERTED     = false;    // pan counter-clockwise positive
        public static final double TURRET_ABS_ENC_SCALE         = 360.0;
        public static final double TURRET_ABS_ENC_POS_OFFSET    = -180.0;
        // The encoder is a Canandmag that is zero calibrated with its button, so there is no zero offset.
        public static final double TURRET_ABS_ENC_ZERO_OFFSET   = 0.0;

        public static final double CAM_ROTATE_RADIUS            = 5.800896;         // inches from turret center
        // Turret position history for camera frames, which are processed some time after they were taken.
        public static final double TURRET_HISTORY_TIME          = 1.0;              // in seconds
        public static final double TURRET_SAMPLE_INTERVAL       = 0.01;             // in seconds
        public static final double LTURRET_X_OFFSET             = TURRET_X_OFFSET;  // inches from robot center
        public static final double LTURRET_Y_OFFSET             = 7.375;            // inches from robot center
        public static final double RTURRET_X_OFFSET             = TURRET_X_OFFSET;  // inches from robot center
        public static final double RTURRET_Y_OFFSET             = -7.376;           // inches from robot center

        // Common Transfer Motor Characteristics
        public static final MotorType TRANSFER_MOTOR_TYPE       = MotorType.CanSparkMax;
        public static final SparkMaxMotorParams TRANSFER_SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final double TRANSFER_INTAKE_POWER        = 1.0;
        public static final double TRANSFER_EJECT_POWER         = 0.5;
        public static final double TRANSFER_RETAIN_POWER        = 0.0;
        public static final double TRANSFER_INTAKE_FINISH_DELAY = 0.0;
        public static final double TRANSFER_EJECT_FINISH_DELAY  = 0.0;
        // Left Transfer Motor Characteristics
        public static final String LTRANSFER_NAME               = SUBSYSTEM_NAME + ".LeftTransfer";
        public static final String LTRANSFER_MOTOR_NAME         = SUBSYSTEM_NAME + ".LeftTransferMotor";
        public static final boolean LTRANSFER_MOTOR_INVERTED    = true;
        public static final int LTRANSFER_MOTOR_CANID           = RobotParams.HwConfig.CANID_LTRANSFER_MOTOR;
        public static final String LTRANSFER_BACK_SENSOR_NAME   = SUBSYSTEM_NAME + "LeftTransferBackSensor";
        public static final boolean LTRANSFER_BACK_SENSOR_INVERTED = false;
        // Right Transfer Motor Characteristics
        public static final String RTRANSFER_NAME               = SUBSYSTEM_NAME + ".RightTransfer";
        public static final String RTRANSFER_MOTOR_NAME         = SUBSYSTEM_NAME + ".RightTransferMotor";
        public static final boolean RTRANSFER_MOTOR_INVERTED    = false;
        public static final int RTRANSFER_UPPER_MOTOR_CANID     = RobotParams.HwConfig.CANID_RTRANSFER_MOTOR;
        public static final String RTRANSFER_BACK_SENSOR_NAME   = SUBSYSTEM_NAME + "RightTransferBackSensor";
        public static final boolean RTRANSFER_BACK_SENSOR_INVERTED = false;
        // Feeder Motor Characteristics
        public static final MotorType FEEDER_MOTOR_TYPE         = MotorType.CanSparkMax;
        public static final SparkMaxMotorParams FEEDER_SPARKMAX_PARAMS = new SparkMaxMotorParams(true);
        public static final String FEEDER_MOTOR_NAME            = SUBSYSTEM_NAME + ".FeederMotor";
        public static final boolean FEEDER_MOTOR_INVERTED       = false;
        public static final int FEEDER_MOTOR_CANID              = RobotParams.HwConfig.CANID_FEEDER_MOTOR;
        public static final double FEEDER_FORWARD_POWER         = 1.0;
        public static final double FEEDER_REVERSE_POWER         = -0.5;
    }   //class Params

    private static class GoalTrackingState
    {
        TrackingMode trackingMode = TrackingMode.Disabled;
        TrcLookupTable shootParamsTable = null;
        TrcPose2d goalFieldPose = null;
        AimInfo rightShooterAimInfo = null;
        TrcTriggerThresholdZones fieldLengthTrigger = null;
        TrcTriggerThresholdZones fieldWidthTrigger = null;
        TrcShooter.TargetTrackingParams goalTrackingParams = null;
        TrcEvent turretReadyEvent = null;
        double turretReadyTimeout = 0.0;
        // Time when the turret got on target, null if it is not on target.
        Double turretOnTargetTime = null;
        boolean noPassback = false;
    }   //class GoalTrackingState

    private static class ShooterContext
    {
        TrcShooter shooter;
        TrcRollerIntake transfer;
        TrcTimer timer;
        TrcTriggerThresholdRange velTrigger;
        TrcEvent.Callback velTriggerCallback;
        boolean autoStop;
        TrcEvent completionEvent;

        ShooterContext(
            TrcShooter shooter, TrcRollerIntake transfer, TrcTimer timer, TrcTriggerThresholdRange velTrigger,
            TrcEvent.Callback velTriggerCallback, boolean autoStop)
        {
            this.shooter = shooter;
            this.transfer = transfer;
            this.timer = timer;
            this.velTrigger = velTrigger;
            this.velTriggerCallback = velTriggerCallback;
            this.autoStop = autoStop;
            this.completionEvent = null;
        }   //ShooterContext
    }   //class ShooterContext

    public enum TrackingMode
    {
        Disabled,
        AllianceHub,
        Passback
    }   //enum TrackingMode

    private final GoalTrackingState goalTrackingState = new GoalTrackingState();
    private final Robot robot;
    private final TrcShooter leftShooter;
    private final TrcShooter rightShooter;
    private final TrcRollerIntake leftTransfer;
    private final TrcRollerIntake rightTransfer;
    private final TrcMotor turret; 
    private final TrcMotor feeder;
    private final ShooterContext leftShooterContext;
    private final ShooterContext rightShooterContext;
    private final TrcEvent leftTiltZeroCalCallbackEvent;
    private final TrcEvent rightTiltZeroCalCallbackEvent;
    private final TrcEvent turretZeroCalCallbackEvent;
    private final TrcDbgTrace tracer;
    private boolean turretZeroCalibrated = Params.TURRET_HAS_ABS_ENC;
    // Last power sent by each analog action.
    private double prevPanPower = 0.0;
    private double prevManualPanPower = 0.0;
    private double prevTiltPower = 0.0;
    private double prevManualTiltPower = 0.0;
    // Recent turret positions, only used on the main robot thread.
    private final TimeInterpolatableBuffer<Double> turretPosHistory =
        TimeInterpolatableBuffer.createDoubleBuffer(Params.TURRET_HISTORY_TIME);
    private double nextTurretSampleTime = 0.0;

    // Data log entries (see updateDataLog).
    private final TrcDataLog.DoubleEntry leftRpmEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/leftRpm", "rpm");
    private final TrcDataLog.DoubleEntry leftTargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/leftTargetRpm", "rpm");
    private final TrcDataLog.DoubleEntry rightRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rightRpm", "rpm");
    private final TrcDataLog.DoubleEntry rightTargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rightTargetRpm", "rpm");
    private final TrcDataLog.DoubleEntry leftTiltEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/leftTilt", "deg");
    private final TrcDataLog.DoubleEntry rightTiltEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rightTilt", "deg");
    private final TrcDataLog.DoubleEntry turretEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/turret", "deg");
    private final TrcDataLog.DoubleEntry turretTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/turretTarget", "deg");
    private final TrcDataLog.DoubleEntry feederPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/feederPower", null);

    /**
     * Constructor: Creates an instance of the object.
     */
    public Shooter(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL, ButtonAction.class, AnalogAction.class);
        TrcMotor motor;

        this.robot = robot;

        if (RobotParams.Preferences.useLeftShooter)
        {
            FrcShooter.Params lShooterParams = new FrcShooter.Params()
                .setShootMotor1(
                    Params.LSHOOTER_PRIMARY_MOTOR_NAME, Params.SHOOTER_MOTOR_TYPE, Params.LSHOOTER_PRIMARY_MOTOR_INVERTED,
                    true, false, Params.LSHOOTER_PRIMARY_MOTOR_CANID, null, null)
                .setShootMotor2(
                    Params.LSHOOTER_FOLLOWER_MOTOR_NAME, Params.SHOOTER_MOTOR_TYPE, Params.LSHOOTER_FOLLOWER_MOTOR_INVERTED,
                    true, false, Params.LSHOOTER_FOLLOWER_MOTOR_CANID, null, null, true);
            if (Params.SHOOTER_HAS_TILT)
            {
                lShooterParams
                    .setTiltMotor(
                        Params.LTILT_MOTOR_NAME, Params.TILT_MOTOR_TYPE, Params.LTILT_MOTOR_INVERTED, true, true,
                        Params.LTILT_MOTOR_CANID, null, Params.TILT_SPARKMAX_PARAMS,
                        new TrcShooter.PanTiltParams(Params.TILT_POWER_LIMIT, Params.TILT_MIN_POS, Params.TILT_MAX_POS))
                    .setTiltMotorPosPresets(Params.TILT_POS_PRESET_TOLERANCE, Params.TILT_POS_PRESETS);
            }
            leftShooter = new FrcShooter(SUBSYSTEM_NAME + ".LeftShooter", lShooterParams).getShooter();
            motor = leftShooter.getShootMotor1();
            if (motor instanceof FrcCANTalonFX)
            {
                ((FrcCANTalonFX) motor).setFOCEnabled(Params.SHOOTER_FOC_ENABLED);
            }
            motor.setPositionSensorScaleAndOffset(Params.SHOOTER_MOTOR_REV_PER_COUNT, 0.0);
            motor.setVelocityPidParameters(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.LSHOOTER_MOTOR_PID_KP, Params.LSHOOTER_MOTOR_PID_KI, Params.LSHOOTER_MOTOR_PID_KD,
                        Params.LSHOOTER_MOTOR_PID_KF, Params.LSHOOTER_MOTOR_PID_IZONE)
                    .setFFCoefficients(
                        Params.LSHOOTER_MOTOR_FF_KS, Params.LSHOOTER_MOTOR_FF_KV, Params.LSHOOTER_MOTOR_FF_KA)
                    .setPidControlParams(Params.SHOOTER_PID_TOLERANCE_RPM/60.0, Params.SHOOTER_SOFTWARE_PID_ENABLED),
                null);
            motor = leftShooter.getTiltMotor();
            if (motor != null)
            {
                motor.setPositionSensorScaleAndOffset(Params.TILT_MOTOR_DEG_PER_COUNT, Params.TILT_POS_OFFSET);
                motor.setPositionPidParameters(
                    new TrcMotor.PidParams()
                        .setPidCoefficients(
                            Params.LTILT_MOTOR_PID_KP, Params.LTILT_MOTOR_PID_KI, Params.LTILT_MOTOR_PID_KD,
                            Params.LTILT_MOTOR_PID_KF, Params.LTILT_MOTOR_PID_IZONE)
                        .setPidControlParams(Params.TILT_PID_TOLERANCE, Params.TILT_SOFTWARE_PID_ENABLED),
                    null);
                // There is no lower limit switch, enable stall detection for zero calibration.
                motor.setStallProtection(
                    Params.TILT_STALL_MIN_POWER, Params.TILT_STALL_TOLERANCE, Params.TILT_STALL_TIMEOUT,
                    Params.TILT_STALL_RESET_TIMEOUT);
                motor.setCurrentLimit(Params.TILT_CURRENT_LIMIT, 0.0, 0.0);
            }
            if (Params.SHOOTER_HAS_TRANSFER)
            {
                FrcRollerIntake.Params transferParams = new FrcRollerIntake.Params()
                    .setPrimaryMotor(
                        Params.LTRANSFER_MOTOR_NAME, Params.TRANSFER_MOTOR_TYPE, Params.LTRANSFER_MOTOR_INVERTED,
                        true, true, Params.LTRANSFER_MOTOR_CANID, null, Params.TRANSFER_SPARKMAX_PARAMS)
                    .setPowerLevels(
                        Params.TRANSFER_INTAKE_POWER, Params.TRANSFER_EJECT_POWER, Params.TRANSFER_RETAIN_POWER)
                    .setFinishDelays(Params.TRANSFER_INTAKE_FINISH_DELAY, Params.TRANSFER_EJECT_FINISH_DELAY)
                    .setBackDigitalSourceTrigger(
                        Params.LTRANSFER_BACK_SENSOR_NAME, this::getLeftTransferSensorState,
                        TriggerAction.FinishOnTrigger, TriggerMode.OnActive,
                        null, null);
                leftTransfer = new FrcRollerIntake(Params.LTRANSFER_NAME, transferParams).getIntake();
                leftTransfer.motor.disableUpperLimitSwitch();
            }
            else
            {
                leftTransfer = null;
            }
            leftShooterContext = new ShooterContext(
                leftShooter, leftTransfer, new TrcTimer(instanceName + ".leftTriggerTimer"),
                new TrcTriggerThresholdRange(
                    leftShooter + ".ShootMotor1VelTrigger", leftShooter::getShootMotor1RPM),
                this::leftVelTriggerCallback, false);
        }
        else
        {
            leftShooter = null;
            leftTransfer = null;
            leftShooterContext = null;
        }

        if (RobotParams.Preferences.useRightShooter)
        {
            FrcShooter.Params rShooterParams = new FrcShooter.Params()
                .setShootMotor1(
                    Params.RSHOOTER_PRIMARY_MOTOR_NAME, Params.SHOOTER_MOTOR_TYPE,
                    Params.RSHOOTER_PRIMARY_MOTOR_INVERTED, true, false, Params.RSHOOTER_PRIMARY_MOTOR_CANID, null,
                    null)
                .setShootMotor2(
                    Params.RSHOOTER_FOLLOWER_MOTOR_NAME, Params.SHOOTER_MOTOR_TYPE,
                    Params.RSHOOTER_FOLLOWER_MOTOR_INVERTED, true, false, Params.RSHOOTER_FOLLOWER_MOTOR_CANID, null,
                    null, true);
            if (Params.SHOOTER_HAS_TILT)
            {
                rShooterParams
                    .setTiltMotor(
                        Params.RTILT_MOTOR_NAME, Params.TILT_MOTOR_TYPE, Params.RTILT_MOTOR_INVERTED, true, true,
                        Params.RTILT_MOTOR_CANID, null, Params.TILT_SPARKMAX_PARAMS,
                        new TrcShooter.PanTiltParams(Params.TILT_POWER_LIMIT, Params.TILT_MIN_POS, Params.TILT_MAX_POS))
                    .setTiltMotorPosPresets(Params.TILT_POS_PRESET_TOLERANCE, Params.TILT_POS_PRESETS);
            }
            rightShooter = new FrcShooter(SUBSYSTEM_NAME + ".RightShooter", rShooterParams).getShooter();
            motor = rightShooter.getShootMotor1();
            if (motor instanceof FrcCANTalonFX)
            {
                ((FrcCANTalonFX) motor).setFOCEnabled(Params.SHOOTER_FOC_ENABLED);
            }
            motor.setPositionSensorScaleAndOffset(Params.SHOOTER_MOTOR_REV_PER_COUNT, 0.0);
            motor.setVelocityPidParameters(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.RSHOOTER_MOTOR_PID_KP, Params.RSHOOTER_MOTOR_PID_KI, Params.RSHOOTER_MOTOR_PID_KD,
                        Params.RSHOOTER_MOTOR_PID_KF, Params.RSHOOTER_MOTOR_PID_IZONE)
                    .setFFCoefficients(
                        Params.RSHOOTER_MOTOR_FF_KS, Params.RSHOOTER_MOTOR_FF_KV, Params.RSHOOTER_MOTOR_FF_KA)
                    .setPidControlParams(Params.SHOOTER_PID_TOLERANCE_RPM/60.0, Params.SHOOTER_SOFTWARE_PID_ENABLED),
                null);
            motor = rightShooter.getTiltMotor();
            if (motor != null)
            {
                motor.setPositionSensorScaleAndOffset(Params.TILT_MOTOR_DEG_PER_COUNT, Params.TILT_POS_OFFSET);
                motor.setPositionPidParameters(
                    new TrcMotor.PidParams()
                        .setPidCoefficients(
                            Params.RTILT_MOTOR_PID_KP, Params.RTILT_MOTOR_PID_KI, Params.RTILT_MOTOR_PID_KD,
                            Params.RTILT_MOTOR_PID_KF, Params.RTILT_MOTOR_PID_IZONE)
                        .setPidControlParams(Params.TILT_PID_TOLERANCE, Params.TILT_SOFTWARE_PID_ENABLED),
                    null);
                // There is no lower limit switch, enable stall detection for zero calibration.
                motor.setStallProtection(
                    Params.TILT_STALL_MIN_POWER, Params.TILT_STALL_TOLERANCE, Params.TILT_STALL_TIMEOUT,
                    Params.TILT_STALL_RESET_TIMEOUT);
                motor.setCurrentLimit(Params.TILT_CURRENT_LIMIT, 0.0, 0.0);
            }
            if (Params.SHOOTER_HAS_TRANSFER)
            {
                FrcRollerIntake.Params transferParams = new FrcRollerIntake.Params()
                    .setPrimaryMotor(
                        Params.RTRANSFER_MOTOR_NAME, Params.TRANSFER_MOTOR_TYPE, Params.RTRANSFER_MOTOR_INVERTED,
                        true, true, Params.RTRANSFER_UPPER_MOTOR_CANID, null, Params.TRANSFER_SPARKMAX_PARAMS)
                    .setPowerLevels(
                        Params.TRANSFER_INTAKE_POWER, Params.TRANSFER_EJECT_POWER, Params.TRANSFER_RETAIN_POWER)
                    .setFinishDelays(Params.TRANSFER_INTAKE_FINISH_DELAY, Params.TRANSFER_EJECT_FINISH_DELAY)
                    .setBackDigitalSourceTrigger(
                        Params.RTRANSFER_BACK_SENSOR_NAME, this::getRightTransferSensorState,
                        TriggerAction.FinishOnTrigger, TriggerMode.OnActive,
                        null, null);
                rightTransfer = new FrcRollerIntake(Params.RTRANSFER_NAME, transferParams).getIntake();
                rightTransfer.motor.disableUpperLimitSwitch();
            }
            else
            {
                rightTransfer = null;
            }
            rightShooterContext = new ShooterContext(
                rightShooter, rightTransfer, new TrcTimer(instanceName + ".rightTriggerTimer"),
                new TrcTriggerThresholdRange(
                    rightShooter + ".ShootMotor1VelTrigger", rightShooter::getShootMotor1RPM),
                this::rightVelTriggerCallback, false);
        }
        else
        {
            rightShooter = null;
            rightTransfer = null;
            rightShooterContext = null;
        }

        if (Params.HAS_TURRET)
        {
            FrcMotorActuator.Params turretMotorParams = new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    Params.TURRET_MOTOR_NAME, Params.TURRET_MOTOR_TYPE, Params.TURRET_MOTOR_INVERTED, true, true,
                    Params.TURRET_MOTOR_CANID, null, Params.TURRET_SPARKMAX_PARAMS)
                .setPositionPresets(Params.TURRET_POS_PRESET_TOLERANCE, Params.TURRET_POS_PRESETS);

            if (Params.TURRET_HAS_ABS_ENC && Params.TURRET_SYNC_MOTOR_ENC)
            {
                // Sync the encoder of the motor to the absolute encoder. Both are scaled to the unit of degrees.
                turretMotorParams
                    .setMotorAbsoluteEncoderSync(
                        Params.TURRET_ABS_ENC_INVERTED, Params.TURRET_ABS_ENC_ZERO_OFFSET, Params.TURRET_ABS_ENC_SCALE,
                        Params.TURRET_ABS_ENC_POS_OFFSET)
                    .setPositionScaleAndOffset(Params.TURRET_MOTOR_DEG_PER_COUNT, Params.TURRET_POS_OFFSET);
            }
            else if (Params.TURRET_HAS_ABS_ENC)
            {
                // Absolute encoder is in rotations, scale it to the unit of degrees.
                turretMotorParams
                    .setMotorAbsoluteEncoder(Params.TURRET_ABS_ENC_INVERTED, Params.TURRET_ABS_ENC_ZERO_OFFSET)
                    .setPositionScaleAndOffset(Params.TURRET_ABS_ENC_SCALE, Params.TURRET_ABS_ENC_POS_OFFSET);
            }
            else
            {
                // Scale the motor relative encoder to the unit of degrees.
                turretMotorParams.setPositionScaleAndOffset(
                    Params.TURRET_MOTOR_DEG_PER_COUNT, Params.TURRET_POS_OFFSET);
            }

            turret = new FrcMotorActuator(turretMotorParams).getMotor();
            turret.setPositionPidParameters(
                new PidParams()
                    .setPidCoefficients(
                        Params.TURRET_MOTOR_PID_KP, Params.TURRET_MOTOR_PID_KI, Params.TURRET_MOTOR_PID_KD,
                        Params.TURRET_MOTOR_PID_KF, Params.TURRET_MOTOR_PID_IZONE)
                    .setPidControlParams(
                        Params.TURRET_PID_TOLERANCE, Params.TURRET_PID_SETTLING, Params.TURRET_SOFTWARE_PID_ENABLED),
                this::getTurretPosition);
            // turret.enableMotionProfile(
            //     Params.TURRET_SOFTWARE_PID_ENABLED, Params.TURRET_MAX_VELOCITY, Params.TURRET_MAX_ACCELERATION,
            //     0.0, 0.0, Params.TURRET_PID_TOLERANCE);
            // There is no lower limit switch, enable stall detection for zero calibration.
            turret.setStallProtection(
                Params.TURRET_STALL_MIN_POWER, Params.TURRET_STALL_TOLERANCE, Params.TURRET_STALL_TIMEOUT,
                Params.TURRET_STALL_RESET_TIMEOUT);
            turret.setCurrentLimit(Params.TURRET_CURRENT_LIMIT, 0.0, 0.0);
        }
        else
        {
            turret = null;
        }

        if (Params.HAS_FEEDER)
        {
            FrcMotorActuator.Params feederMotorParams = new FrcMotorActuator.Params()
                .setPrimaryMotor(
                    Params.FEEDER_MOTOR_NAME, Params.FEEDER_MOTOR_TYPE, Params.FEEDER_MOTOR_INVERTED, true, true,
                    Params.FEEDER_MOTOR_CANID, null, Params.FEEDER_SPARKMAX_PARAMS);
            feeder = new FrcMotorActuator(feederMotorParams).getMotor();
        }
        else
        {
            feeder = null;
        }

        leftTiltZeroCalCallbackEvent = new TrcEvent(instanceName + ".leftTiltZeroCalCallback");
        rightTiltZeroCalCallbackEvent = new TrcEvent(instanceName + ".rightTiltZeroCalCallback");
        turretZeroCalCallbackEvent = new TrcEvent(instanceName + ".turretZeroCalCallback");
        tracer = leftShooter != null? leftShooter.tracer: rightShooter.tracer;

        // Tune items that measure the gains.
        if (leftShooter != null)
        {
            addShooterCharacterization(
                leftShooter, Params.LSHOOTER_PRIMARY_MOTOR_NAME, Params.LTILT_MOTOR_NAME);
        }

        if (rightShooter != null)
        {
            addShooterCharacterization(
                rightShooter, Params.RSHOOTER_PRIMARY_MOTOR_NAME, Params.RTILT_MOTOR_NAME);
        }

        if (turret != null)
        {
            addCharacterization(
                Params.TURRET_MOTOR_NAME, turret,
                CmdMechanismCharacterization.Params.forPosition(Params.TURRET_MIN_POS, Params.TURRET_MAX_POS)
                    .setMaxPower(Params.TURRET_POWER_LIMIT));
        }

        synchronized (goalTrackingState)
        {
            if (robot.robotBase != null)
            {
                goalTrackingState.fieldLengthTrigger = new TrcTriggerThresholdZones(
                    instanceName + "fieldLengthTrigger", () -> robot.robotBase.driveBase.getXPosition(),
                    RobotParams.Game.fieldLengthTriggerPoints);
                goalTrackingState.fieldLengthTrigger.enableTrigger(TriggerMode.OnBoth, this::fieldTriggerCallback);
                goalTrackingState.fieldWidthTrigger = new TrcTriggerThresholdZones(
                    instanceName + "fieldWidthTrigger", () -> robot.robotBase.driveBase.getYPosition(),
                    RobotParams.Game.fieldWidthTriggerPoints);
                goalTrackingState.fieldWidthTrigger.enableTrigger(TriggerMode.OnBoth, this::fieldTriggerCallback);
            }
        }
    }   //Shooter

    /**
     * This method adds the tune items that measure the gains of the flywheel and the tilt of a shooter.
     *
     * @param shooter specifies the shooter.
     * @param shootMotorName specifies the name of the primary flywheel motor.
     * @param tiltMotorName specifies the name of the tilt motor.
     */
    private void addShooterCharacterization(TrcShooter shooter, String shootMotorName, String tiltMotorName)
    {
        addCharacterization(
            shootMotorName, shooter.getShootMotor1(), CmdMechanismCharacterization.Params.forVelocity());
        if (shooter.getTiltMotor() != null)
        {
            addCharacterization(
                tiltMotorName, shooter.getTiltMotor(),
                CmdMechanismCharacterization.Params.forPosition(Params.TILT_MIN_POS, Params.TILT_MAX_POS)
                    .setMaxPower(Params.TILT_POWER_LIMIT));
        }
    }   //addShooterCharacterization

    /**
     * This method returns the created left shooter.
     *
     * @return created left shooter.
     */
    public TrcShooter getLeftShooter()
    {
        return leftShooter;
    }   //getLeftShooter

    /**
     * This method returns the created right shooter.
     *
     * @return created right shooter.
     */
    public TrcShooter getRightShooter()
    {
        return rightShooter;
    }   //getRightShooter

    /**
     * This method returns the created left transfer.
     *
     * @return created transfer.
     */
    public TrcRollerIntake getLeftTransfer()
    {
        return leftTransfer;
    }   //getLeftTransfer

    /**
     * This method returns the created right transfer.
     *
     * @return created transfer.
     */
    public TrcRollerIntake getRightTransfer()
    {
        return rightTransfer;
    }   //getRightTransfer

    /**
     * This method returns the created turret.
     *
     * @return created turret.
     */
    public TrcMotor getTurret()
    {
        return turret;
    }   //getTurret

    /**
     * This method returns the created feeder.
     *
     * @return created feeder.
     */
    public TrcMotor getFeeder()
    {
        return feeder;
    }   //getFeeder

    /**
     * This method returns the left shooter flywheel velocity target in RPM.
     *
     * @return left shooter flywheel velocity target in RPM.
     */
    public double getLeftFlywheelTargetRPM()
    {
        return leftShooter != null? leftShooter.getShootMotor1TargetRPM(): 0.0;
    }   //getLeftFlywheelTargetRPM

    /**
     * This method returns the left shooter flywheel velocity in RPM.
     *
     * @return left shooter flywheel velocity in RPM.
     */
    public double getLeftFlywheelRPM()
    {
        return leftShooter != null ? leftShooter.getShootMotor1RPM(): 0.0;
    }   //getLeftFlywheelRPM

    /**
     * This method returns the right shooter flywheel velocity target in RPM.
     *
     * @return right shooter flywheel velocity target in RPM.
     */
    public double getRightFlywheelTargetRPM()
    {
        return rightShooter != null? rightShooter.getShootMotor1TargetRPM(): 0.0;
    }   //getRightFlywheelTargetRPM

    /**
     * This method returns the right shooter flywheel velocity in RPM.
     *
     * @return right shooter flywheel velocity in RPM.
     */
    public double getRightFlywheelRPM()
    {
        return rightShooter != null? rightShooter.getShootMotor1RPM(): 0.0;
    }   //getRightFlywheelRPM

    /**
     * This method sets the flywheel RPM of both shooters.
     *
     * @param leftFlywheelRPM specifies the left shooter flywheel RPM.
     * @param rightFlywheelRPM specifies the right shooter flywheel RPM, can be null to leave it alone.
     */
    public void setFlywheelRPM(Double leftFlywheelRPM, Double rightFlywheelRPM)
    {
        if (leftShooter != null && leftFlywheelRPM != null)
        {
            leftShooter.setShootMotorRPM(leftFlywheelRPM, null);
        }

        if (rightShooter != null && rightFlywheelRPM != null)
        {
            rightShooter.setShootMotorRPM(rightFlywheelRPM, null);
        }
    }   //setFlywheelRPM

    /**
     * This method stops both the left and right shooters.
     */
    public void stopFlywheel()
    {
        if (leftShooter != null) leftShooter.stopShootMotors();
        if (rightShooter != null) rightShooter.stopShootMotors();
    }   //stopFlywheel

    /**
     * This method stops both the left right tilt motors.
     */
    public void stopTilt()
    {
        // Retract hood, fire and forget.
        TrcEvent leftTiltEvent = new TrcEvent("stopLeftTilt");
        TrcEvent rightTiltEvent = new TrcEvent("stopRightTilt");
        leftTiltEvent.setCallback(this::stopTiltCallback, "StopLeftTilt");
        rightTiltEvent.setCallback(this::stopTiltCallback, "StopRightTilt");
        if (leftShooter != null) leftShooter.setTiltAngle(null, Params.TILT_MIN_POS, leftTiltEvent, 0.0);
        if (rightShooter != null) rightShooter.setTiltAngle(null, Params.TILT_MIN_POS, rightTiltEvent, 0.0);
    }   //stopTilt

    /**
     * This method is called if stopTilt was completed or canceled.
     *
     * @param ctxt specifies a string indicating the callback is for the left or the right shooter.
     * @param canceled specifies true if the operation was canceled.
     */
    private void stopTiltCallback(Object ctxt, boolean canceled)
    {
        String who = (String) ctxt;
        if (canceled)
        {
            tracer.traceDebug(instanceName, who + " was canceled.");
        }
        else
        {
            tracer.traceDebug(instanceName, who + " was completed.");
        }
    }   //stopTiltCallback

    /**
     * This method stops both the left right pan motors.
     */
    public void stopPan()
    {
        if (leftShooter != null) leftShooter.panMotor.cancel();
        if (rightShooter != null) rightShooter.panMotor.cancel();
    }   //stopPan

    /**
     * This method returns the turret position and make sure it is not in the forbidden zone.
     *
     * @return turret position.
     */
    public double getTurretPosition()
    {
        double pos = 0.0;

        if (turret != null)
        {
            pos = turret.getPosition();
            if (pos > Params.TURRET_FORBIDDEN_MAX_POS)
            {
                // Past the min stop, the encoder wraps around to +180.
                pos = Params.TURRET_MIN_POS;
            }
        }

        return pos;
    }   //getTurretPosition

    /**
     * This method returns the turret position at the given time in the recent past.
     *
     * @param timestamp specifies the time in seconds.
     * @return turret position at that time, the current position if there is no history yet.
     */
    public double getTurretPosition(double timestamp)
    {
        return turretPosHistory.getSample(timestamp).orElseGet(this::getTurretPosition);
    }   //getTurretPosition

    /**
     * This method records the turret position for getTurretPosition(timestamp). It must be called periodically on the
     * main robot thread.
     */
    public void recordTurretPosition()
    {
        double currTime = TrcTimer.getCurrentTime();

        if (turret != null && currTime >= nextTurretSampleTime)
        {
            turretPosHistory.addSample(currTime, getTurretPosition());
            nextTurretSampleTime = currTime + Params.TURRET_SAMPLE_INTERVAL;
        }
    }   //recordTurretPosition

    /**
     * This method checks if the left or the right shooter is active.
     *
     * @return true if either the left or the right shooter is active, false if both inactive.
     */
    public boolean isActive() 
    {
        return leftShooter.isActive() || rightShooter.isActive();
    }   //isActive

    /**
     * This method returns the left transfer back sensor state.
     *
     * @return transfer back sensor state, null if transfer does not exist.
     */
    public boolean getLeftTransferSensorState()
    {
        return leftTransfer != null && leftTransfer.motor.isUpperLimitSwitchActive();
    }   //getLeftTransferSensorState

    /**
     * This method returns the right transfer back sensor state.
     *
     * @return transfer back sensor state, null if transfer does not exist.
     */
    public boolean getRightTransferSensorState()
    {
        return rightTransfer != null && rightTransfer.motor.isUpperLimitSwitchActive();
    }   //getRightTransferSensorState

    /**
     * This method is called when the robot crosses the field length/width zones.
     *
     * @param context specifies the trigger zone info.
     * @param canceled specifies true if the trigger is canceled.
     */
    private void fieldTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            synchronized (goalTrackingState)
            {
                if (goalTrackingState.trackingMode != TrackingMode.Disabled)
                {
                    // We crossed field zones, let's re-evaluate tracking modes.
                    tracer.traceInfo(
                        instanceName, "FieldTriggerCallback: canceled=%s, zoneCtxt=%s",
                        canceled, (TrcTriggerThresholdZones.TriggerInfo) context);
                    setupGoalTrackingMode();
                }
            }
        }
    }   //fieldTriggerCallback

    /**
     * This method checks if Goal Tracking is enabled.
     *
     * @return true if Goal Tracking is enabled, false if disabled.
     */
    public boolean isGoalTrackingEnabled()
    {
        synchronized (goalTrackingState)
        {
            return goalTrackingState.trackingMode != TrackingMode.Disabled;
        }
    }   //isGoalTrackingEnabled

    /**
     * This method returns the tracking mode.
     *
     * @return goal tracking mode.
     */
    public TrackingMode getGoalTrackingMode()
    {
        synchronized (goalTrackingState)
        {
            return goalTrackingState.trackingMode;
        }
    }   //getGoalTrackingMode

    /**
     * This method returns the current goal tracking parameters.
     *
     * @return goal tracking parameters, null if Goal Tracking is not enabled.
     */
    public TrcShooter.TargetTrackingParams getGoalTrackingParams()
    {
        synchronized (goalTrackingState)
        {
            return isGoalTrackingEnabled()? goalTrackingState.goalTrackingParams: null;
        }
    }   //getGoalTrackingParams

    /**
     * This method returns the current goal tracking no passback parameter.
     *
     * @return goal tracking no passback parameters.
     */
    public boolean getGoalTrackingNoPassbackParams()
    {
        synchronized (goalTrackingState)
        {
            return goalTrackingState.noPassback;
        }
    }   //getGoalTrackingNoPassbackParams

    /**
     * This method returns the tracked goal field pose.
     *
     * @return goal field pose.
     */
    public TrcPose2d getGoalFieldPose()
    {
        synchronized (goalTrackingState)
        {
            TrcPose2d goalFieldPose = goalTrackingState.goalFieldPose;
            if (goalFieldPose == null)
            {
                // Goal Tracking is not ON, just use the alliance's Hub pose.
                Alliance alliance = FrcAuto.autoChoices.alliance;
                goalFieldPose = robot.adjustPoseByAlliance(alliance, RobotParams.Game.BLUE_HUB_POSE);
            }
            return goalFieldPose;
        }
    }   //getGoalFieldPose

    /**
     * This method re-evaluates the goal tracking mode by examining the robot's location on the field and the
     * current alliance color. This method assumes the caller has synchronization lock on goalTrackingState.
     */
    private void setupGoalTrackingMode()
    {
        Alliance alliance = FrcAuto.autoChoices.alliance;
        int fieldLengthZone = goalTrackingState.fieldLengthTrigger.getCurrentZone();
        int fieldWidthZone = goalTrackingState.fieldWidthTrigger.getCurrentZone();

        goalTrackingState.trackingMode =
            goalTrackingState.noPassback ||
            fieldLengthZone == 0 && alliance == Alliance.BLUE ||
            fieldLengthZone == RobotParams.Game.fieldLengthTriggerPoints.length && alliance == Alliance.RED?
                TrackingMode.AllianceHub: TrackingMode.Passback;

        if (goalTrackingState.trackingMode == TrackingMode.AllianceHub)
        {
            // Alliance Hub tracking mode.
            goalTrackingState.goalFieldPose =
                robot.adjustPoseByAlliance(alliance, RobotParams.Game.BLUE_HUB_POSE);
            goalTrackingState.shootParamsTable = hubShootParamsTable;
            tracer.traceInfo(
                instanceName, "AlliancHub: alliance=%s, fieldLengthZone=%d, fieldWidthZone=%d.",
                alliance, fieldLengthZone, fieldWidthZone);
        }
        else
        {
            // Passback tracking mode.
            // Check if we should point to the audience side or the scoretable side.
            TrcPose2d blueGoalPose = 
                    fieldWidthZone >= 2 && alliance == Alliance.BLUE ||
                    fieldWidthZone < 2 && alliance == Alliance.RED?
                        RobotParams.Game.BLUE_PASSBACK_AUDIENCE_SIDE:   // TODO: CodeReview - this is wrong!
                        RobotParams.Game.BLUE_PASSBACK_SCORETABLE_SIDE;
            goalTrackingState.goalFieldPose = robot.adjustPoseByAlliance(alliance, blueGoalPose);
            goalTrackingState.shootParamsTable = passbackShootParamsTable;
            // Check for hub shadow zone and trench zone.
            if (fieldLengthZone == 1 || fieldLengthZone == 6 ||
                (fieldWidthZone == 1 || fieldWidthZone == 2) && (fieldLengthZone == 2 || fieldLengthZone == 5))
            {
                // We are in hub shadown zone or trench zone, don't passback there.
                if (isAutoShootActive())
                {
                    // robot.autoShootTask.cancel();
                    // We want to hold the shooter to the correct location, pause shooting
                    if (robot.leftTransfer != null && robot.leftTransfer.isActive()) {
                        robot.leftTransfer.cancel();
                        enteredShadowZoneLTransfer = robot.leftTransfer.getPower();
                    }
                    if (robot.rightTransfer != null && robot.rightTransfer.isActive()) {
                        robot.rightTransfer.cancel();
                        enteredShadowZoneRTransfer = robot.rightTransfer.getPower();
                    }
                    double feederPower = robot.feeder.getPower();
                    if (robot.feeder != null && feederPower != 0.0) {
                        robot.feeder.cancel();
                        enteredShadowZoneFeeder = feederPower;
                    }
                }
            }
            else 
            {
                if (enteredShadowZoneFeeder != null) {
                    robot.feeder.setPower(enteredShadowZoneFeeder);
                    enteredShadowZoneFeeder = null;
                }
                if (enteredShadowZoneLTransfer != null) {
                    robot.leftTransfer.setPower(enteredShadowZoneLTransfer);
                    enteredShadowZoneLTransfer = null;
                }
                if (enteredShadowZoneRTransfer != null) {
                    robot.rightTransfer.setPower(enteredShadowZoneRTransfer);
                    enteredShadowZoneRTransfer = null;
                }
            }
            tracer.traceInfo(
                instanceName,
                "PassingBack: alliance=%s, fieldLengthZone=%d, fieldWidthZone=%d, blueGoalPose= %s, goalFieldPose=%s.",
                alliance, fieldLengthZone, fieldWidthZone, blueGoalPose, goalTrackingState.goalFieldPose);
        }
        goalTrackingState.rightShooterAimInfo = null;

        tracer.traceInfo(
            instanceName, "GoalTracking(trackingMode=%s, goalPose=%s, noPassback=%s).",
            goalTrackingState.trackingMode, goalTrackingState.goalFieldPose, goalTrackingState.noPassback);
    }   //setupGoalTrackingMode

    /**
     * This method enables GoalTracking.
     *
     * @param goalTrackingParams specifies the Goal Tracking parameters.
     * @param noPassback specifies true to force shooters to tracking AllianceHub only.
     */
    public void enableGoalTracking(TrcShooter.TargetTrackingParams goalTrackingParams, boolean noPassback)
    {
        tracer.traceInfo(
            instanceName, "EnableGoalTracking: goalTrackingParams=%s, noPassback=%s",
            goalTrackingParams, noPassback);
        synchronized (goalTrackingState)
        {
            goalTrackingState.goalTrackingParams = goalTrackingParams;
            goalTrackingState.noPassback = noPassback;
            setupGoalTrackingMode();

            if (leftShooter != null)
            {
                leftShooter.enableTargetTracking(goalTrackingState.goalTrackingParams, this::getLeftShooterAimInfo);
            }

            if (rightShooter != null)
            {
                rightShooter.enableTargetTracking(goalTrackingState.goalTrackingParams, this::getRightShooterAimInfo);
            }
        }
    }   //enableGoalTracking

    /**
     * This method enables GoalTracking with the speicified tracking mode.
     *
     * @param trackFlywheel specifies true to change flywheel speed according to distance to goal, false to not
     *        change flywheel speed.
     * @param trackTiltPos specifies true to change tilt position according to distance to goal, false to not
     *        change tilt position.
     * @param trackPanPos specifies true to change pan position according to goal bearing, false to not
     *        change pan position.
     * @param noPassback specifies true to force shooters to tracking AllianceHub only.
     */
    public void enableGoalTracking(
        boolean trackFlywheel, boolean trackTiltPos, boolean trackPanPos, boolean noPassback)
    {
        enableGoalTracking(new TrcShooter.TargetTrackingParams(trackFlywheel, trackTiltPos, trackPanPos), noPassback);
    }   //enableGoalTracking

    /**
     * This method disables GoalTracking.
     */
    public void disableGoalTracking()
    {
        synchronized (goalTrackingState)
        {
            goalTrackingState.trackingMode = TrackingMode.Disabled;
            goalTrackingState.shootParamsTable = null;
            goalTrackingState.goalFieldPose = null;
            goalTrackingState.rightShooterAimInfo = null;
            goalTrackingState.turretOnTargetTime = null;

            if (leftShooter != null)
            {
                leftShooter.disableTargetTracking();
            }

            if (rightShooter != null)
            {
                rightShooter.disableTargetTracking();
            }
        }
    }   //disableGoalTracking

    /**
     * This method checks if one of the auto shoot tasks is shooting.
     *
     * @return true if TaskAutoShoot or TaskAutoShootV3 is active, false otherwise.
     */
    private boolean isAutoShootActive()
    {
        return robot.autoShootTask != null && robot.autoShootTask.isActive() ||
               robot.autoShootTaskV3 != null && robot.autoShootTaskV3.isActive();
    }   //isAutoShootActive

    /**
     * This method cancels the auto shoot task that is active, if there is one.
     */
    private void cancelAutoShoot()
    {
        if (robot.autoShootTask != null) robot.autoShootTask.cancel();
        if (robot.autoShootTaskV3 != null) robot.autoShootTaskV3.cancel();
    }   //cancelAutoShoot

    /**
     * This method is called by left shooter GoalTracking to get AimInfo for aiming at the target.
     *
     * @return AimInfo containing information to aim at the target.
     */
    private AimInfo getLeftShooterAimInfo()
    {
        synchronized (goalTrackingState)
        {   
            AimInfo aimInfo = null;
            TrcPose2d targetPose = robot.getShooterToTargetPose();
            // Get AimInfo by Oodometry.
            if (targetPose != null)
            {
                Interpolation interpolation = Dashboard.getShooterInterpolation();
                TrcLookupTable.Entry shootParams =
                    goalTrackingState.shootParamsTable.get(Math.hypot(targetPose.x, targetPose.y), interpolation);
                // Do robot motion compensation if enabled (aka SOTM).
                if (dashboard.getBoolean(
                        Dashboard.DBKEY_SHOOTER_USE_MOTION_COMPENSATION,
                        RobotParams.Preferences.useMotionCompensation) &&
                    isAutoShootActive())
                {
                    // Compensate for robot motion.
                    TargetInfo targetInfo = leftShooter.compensateRobotMotion(
                        robot.robotBase.driveBase,
                        Params.TURRET_X_OFFSET, Params.TURRET_Y_OFFSET,
                        this::getTargetInfo,
                        new TargetInfo(
                            targetPose,
                            new AimInfo(shootParams.outputs[0],
                                        null,
                                        null,
                                        shootParams.outputs[1]),
                            shootParams.outputs[2]),
                        0.0, 0.0001, 15, Params.SHOOTER_EXIT_DELAY);
                    // TargetInfo targetInfo = compensateRobotMotion(
                    //     robot.robotBase.driveBase, this::getTargetInfo,
                    //     new TargetInfo(
                    //         targetPose,
                    //         new AimInfo(shootParams.outputs[0],
                    //                     null,
                    //                     null,
                    //                     shootParams.outputs[1]),
                    //         shootParams.outputs[2]),
                    //     5, Params.SHOOTER_EXIT_DELAY);
                    targetPose = targetInfo.targetPose;
                    shootParams = goalTrackingState.shootParamsTable.get(
                        Math.hypot(targetPose.x, targetPose.y), interpolation);
                }

                double panAngle = Math.toDegrees(Math.atan2(targetPose.y, targetPose.x));
                double targetPanAngle = leftShooter.adjustPanAngleToAvoidCrossover(
                    panAngle, Params.TURRET_MIN_POS, Params.TURRET_MAX_POS);
                if (isAutoShootActive() && Math.abs(panAngle - targetPanAngle) > 180.0)
                {
                    tracer.traceInfo(instanceName, "Wrapping around hard stop, stop AutoShoot.");
                    cancelAutoShoot();
                }
                double absPanAngle = Math.abs(targetPanAngle);
                boolean inConflictZone =
                    absPanAngle >= Params.TURRET_CONFLICT_ZONE_LOW && absPanAngle <= Params.TURRET_CONFLICT_ZONE_HIGH;
                boolean leftIsFront = targetPanAngle > 0.0;
                double leftFlywheelRPM, rightFlywheelRPM;

                if (!inConflictZone)
                {
                    leftFlywheelRPM = rightFlywheelRPM = shootParams.outputs[0];
                }
                else if (leftIsFront)
                {
                    leftFlywheelRPM = shootParams.outputs[0] - Params.SHOOTER_RPM_CONFLICT_ZONE_ADJ;
                    rightFlywheelRPM = shootParams.outputs[0] + Params.SHOOTER_RPM_CONFLICT_ZONE_ADJ;
                }
                else
                {
                    leftFlywheelRPM = shootParams.outputs[0] + Params.SHOOTER_RPM_CONFLICT_ZONE_ADJ;
                    rightFlywheelRPM = shootParams.outputs[0] - Params.SHOOTER_RPM_CONFLICT_ZONE_ADJ;
                }

                aimInfo = new AimInfo(leftFlywheelRPM, null, targetPanAngle, shootParams.outputs[1]);
                goalTrackingState.rightShooterAimInfo = aimInfo.clone();
                goalTrackingState.rightShooterAimInfo.flywheel1RPM = rightFlywheelRPM;
                // Shooter aim only controls flywheel RPM and tilt angle, we control the turret position here.
                if (turret != null && goalTrackingState.goalTrackingParams.trackPanPos)
                {
                    turret.setPosition(0.0, aimInfo.panAngle, true, Params.TURRET_POWER_LIMIT, null, 0.0);
                    // Don't give turretReadyEvent to setPosition: this is called in every loop, and the next call would
                    // cancel it.
                    double currTime = TrcTimer.getCurrentTime();
                    if (!turret.isPositionOnTarget())
                    {
                        goalTrackingState.turretOnTargetTime = null;
                    }
                    else if (goalTrackingState.turretOnTargetTime == null)
                    {
                        goalTrackingState.turretOnTargetTime = currTime;
                    }

                    if (goalTrackingState.turretReadyEvent != null &&
                        (goalTrackingState.turretOnTargetTime != null &&
                         currTime >= goalTrackingState.turretOnTargetTime + Params.TURRET_SETTLING_TIME ||
                         goalTrackingState.turretReadyTimeout > 0.0 &&
                         currTime >= goalTrackingState.turretReadyTimeout))
                    {
                        // turretReadyEvent is a one-shot event, so consume it.
                        goalTrackingState.turretReadyEvent.signal();
                        goalTrackingState.turretReadyEvent = null;
                        goalTrackingState.turretReadyTimeout = 0.0;
                    }
                }
                tracer.traceDebug(
                    instanceName, "aimInfo=%s, distance=%f, bearing=%f",
                    aimInfo, Math.hypot(targetPose.x, targetPose.y), targetPanAngle);
            }
            else
            {
                goalTrackingState.rightShooterAimInfo = null;
            }

            return aimInfo;
        }
    }   //getLeftShooterAimInfo

    // private static final boolean COMPENSATE_ROBOT_ROTATION = false;
    // /**
    //  * This method compensates the TargetInfo by the motion of the robot.
    //  *
    //  * @param driveBase specifies the drive base object.
    //  * @param targetInfoSource specifies the method to call to recompute TargetInfo by current target pose.
    //  * @param targetInfo specifies the original TargetInfo.
    //  * @param tofErrorThreshold specifies the TimeOfFlight error threshold to terminate iterations.
    //  * @param maxIterations specifies the maximum number of iterations.
    //  * @param shooterExitDelay specifies the delay in seconds between when this method is called and the ball
    //  *        exits the shooter. TOF only accounts after the ball exits the shooter.
    //  * @return compensated Target Info.
    //  */
    // public TargetInfo compensateRobotMotion(
    //     TrcDriveBase driveBase,
    //     TargetInfoSource targetInfoSource,
    //     TargetInfo targetInfo,
    //     int maxIterations,
    //     double shooterExitDelay)
    // {
    //     TargetInfo compensatedInfo = targetInfo;
    //     TrcPose2d robotVel = driveBase.getRobotVelocity();
    //     double vxRobot = robotVel.x;
    //     double vyRobot = robotVel.y;
    //     double omegaDeg = COMPENSATE_ROBOT_ROTATION ? driveBase.getTurnRate() : 0.0;
    //     double tof = targetInfo.tof;
    //     TrcPose2d originalTargetPose = targetInfo.targetPose;

    //     for (int i = 0; i < maxIterations; i++)
    //     {
    //         double tofTotal = tof + shooterExitDelay;
    //         TrcPose2d compensation = new TrcPose2d(
    //             -vxRobot * tofTotal,
    //             -vyRobot * tofTotal,
    //             -omegaDeg * tofTotal
    //         );
    //         TrcPose2d adjustedPose = originalTargetPose.addRelativePose(compensation);
    //         TargetInfo newInfo = targetInfoSource.getTargetInfo(adjustedPose);
    //         double predictedTof = newInfo.tof;
    //         double g = predictedTof - tof;
    //         // From our original tof error threshold, will need to be tuned
    //         /** Small step used to numerically approximate the derivative f'(t) by comparing tof at nearby time values.
    //         Epsilon should be small enough for accurate slope estimation while avoiding floating point noise. */
    //         // Will need to be tuned
    //         double epsilon = 0.001;
    //         double tofPerturbed = tof + epsilon;
    //         double tofTotalPerturbed = tofPerturbed + shooterExitDelay;
    //         TrcPose2d compensationPerturbed = new TrcPose2d(
    //             -vxRobot * tofTotalPerturbed,
    //             -vyRobot * tofTotalPerturbed,
    //             -omegaDeg * tofTotalPerturbed
    //         );

    //         TrcPose2d adjustedPosePerturbed =
    //             originalTargetPose.addRelativePose(compensationPerturbed);
    //         TargetInfo perturbedInfo =
    //             targetInfoSource.getTargetInfo(adjustedPosePerturbed);
    //         double predictedTofPerturbed = perturbedInfo.tof;
    //         double gPrime = (predictedTofPerturbed - predictedTof) / epsilon - 1.0;
    //         /** Prevents instability when the derivative is too close to zero, which would cause the Newton 
    //         update (g/gPrime) extremely large of undefined. */
    //         // Will need to be tuned
    //         if (Math.abs(gPrime) < 0.0001)
    //         {
    //             break;
    //         }

    //         double delta = g / gPrime;
    //         tof = tof - delta;
    //         compensatedInfo = newInfo;
    //         /** Stops iteration when the Newton update becomes very small, meaning the solution has effectively converged. */
    //         // Will need to be tuned
    //         if (Math.abs(delta) < 0.002)
    //         {
    //             tracer.traceWarn(instanceName, "Stopping iteration because the Newton update is very small");
    //             break;
    //         }
    //     }

    //     return compensatedInfo;
    // }

    /**
     * This method is called by right shooter GoalTracking to get AimInfo for aiming at the target.
     *
     * @return AimInfo containing information to aim at the target.
     */
    private AimInfo getRightShooterAimInfo()
    {
        synchronized (goalTrackingState)
        {
            // Right shooter just follows the AimInfo determined by the left shooter.
            return goalTrackingState.rightShooterAimInfo;
        }
    }   //getRightShooterAimInfo

    /**
     * This method is called by compensateRobotMotion to get the TargetInfo of a given target distance.
     *
     * @param targetPose specifies the targetPose for looking up TOF in the shooting table. This is used by
     *        compensateRobotMotion. This assumes the caller has acquired the goalTrackingState lock.
     * @return targetInfo with the specified targetPose.
     */
    private TargetInfo getTargetInfo(TrcPose2d targetPose)
    {
        // Called by compensateRobotMotion.
        TrcLookupTable.Entry shootParams =
            goalTrackingState.shootParamsTable.get(
                Math.hypot(targetPose.x, targetPose.y), Dashboard.getShooterInterpolation());

        tracer.traceDebug(instanceName, "targetPose=" + targetPose + ", shootParams=" + shootParams + "");
        return new TargetInfo(
            targetPose,
            new AimInfo(shootParams.outputs[0],
                        null,
                        Math.toDegrees(Math.atan2(targetPose.y, targetPose.x)),
                        shootParams.outputs[1]),
            shootParams.outputs[2]);
    }   //getTargetInfo

    /**
     * This method checks if the turret is zero calibrated.
     *
     * @return true if turret is zero calibrated, false otherwise.
     */
    public boolean isTurretZeroCalibrated()
    {
        return turretZeroCalibrated;
    }   //isTurretZeroCalibrated

    /**
     * This method waits for the turret finished aiming the target and will signal the given event.
     *
     * @param event specifies the event to signal when aiming is on-target.
     * @param timeout specifies timeout in seconds.
     */
    public void waitForTurretReady(TrcEvent event, double timeout)
    {
        synchronized (goalTrackingState)
        {
            goalTrackingState.turretReadyEvent = event;
            goalTrackingState.turretReadyTimeout = timeout > 0.0? TrcTimer.getCurrentTime() + timeout: 0.0;
        }
    }   //waitForTurretReady

    /**
     * This method is called to launch the fuel into the shooter, typically when TrcShooter has reached shooting
     * velocity and Pan/Tilt have aimed at the target and ready to shoot.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships, null if no ownership required.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param context specifies the shooter context object.
     */
    private void shoot(String owner, TrcEvent completionEvent, Object context)
    {
        ShooterContext shooterContext = (ShooterContext) context;

        if (shooterContext != null)
        {
            tracer.traceInfo(
                instanceName, "shoot(owner=%s, event=%s, shooter=%s, autoStop=%s)",
                owner, completionEvent, shooterContext == leftShooterContext? "leftShooter": "rightShooter",
                shooterContext.autoStop);
            if (shooterContext.autoStop)
            {
                TrcTriggerThresholdRange velTrigger = shooterContext.velTrigger;
                double currFlywheelRPM = shooterContext.shooter.getShootMotor1TargetRPM();

                velTrigger.setTrigger(
                    currFlywheelRPM - Params.SHOOTER_VEL_TRIGGER_THRESHOLD,
                    currFlywheelRPM + Params.SHOOTER_VEL_TRIGGER_THRESHOLD,
                    Params.SHOOTER_VEL_TRIGGER_SETTLING);
                shooterContext.completionEvent = completionEvent;
                velTrigger.enableTrigger(null, TriggerMode.OnInactive, shooterContext.velTriggerCallback);
                shooterContext.timer.set(Params.SHOOTER_VEL_TRIGGER_TIMEOUT, this::velTriggerTimeout, shooterContext);
            }

            shooterContext.transfer.intake(owner, Params.TRANSFER_INTAKE_POWER, 0.0, null);
            if (feeder != null)
            {
                feeder.setPower(owner, 0.0, Params.FEEDER_FORWARD_POWER, 0.0, null);
            }
        }
    }   //shoot

    /**
     * This method is called to launch the fuel into the left shooter, typically when TrcShooter has reached shooting
     * velocity and Pan/Tilt have aimed at the target and ready to shoot.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships, null if no ownership required.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param autoStop specifies true to detect hopper empty and auto stop, false otherwise.
     */
    public void leftShoot(String owner, TrcEvent completionEvent, boolean autoStop)
    {
        leftShooterContext.autoStop = autoStop;
        shoot(owner, completionEvent, leftShooterContext);
    }   //leftShoot

    /**
     * This method is called to launch the fuel into the right shooter, typically when TrcShooter has reached shooting
     * velocity and Pan/Tilt have aimed at the target and ready to shoot.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships, null if no ownership required.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param autoStop specifies true to detect hopper empty and auto stop, false otherwise.
     */
    public void rightShoot(String owner, TrcEvent completionEvent, boolean autoStop)
    {
        rightShooterContext.autoStop = autoStop;
        shoot(owner, completionEvent, rightShooterContext);
    }   //rightShoot

    /**
     * This method is called when the left shooter velocity is triggered usually means a ball has been shot out.
     *
     * @param context not used
     * @param canceled specifies true if the trigger is canceled, false otherwise.
     */
    private void leftVelTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            // Keep resetting trigger timeout as long as balls are shot. It times out when there is no more balls.
            leftShooterContext.timer.set(
                Params.SHOOTER_VEL_TRIGGER_TIMEOUT, this::velTriggerTimeout, leftShooterContext);
        }
    }   //leftVelTriggerCallback

    /**
     * This method is called when the right shooter velocity is triggered usually means a ball has been shot out.
     *
     * @param context not used
     * @param canceled specifies true if the trigger is canceled, false otherwise.
     */
    private void rightVelTriggerCallback(Object context, boolean canceled)
    {
        if (!canceled)
        {
            // Keep resetting trigger timeout as long as balls are shot. It times out when there is no more balls.
            rightShooterContext.timer.set(
                Params.SHOOTER_VEL_TRIGGER_TIMEOUT, this::velTriggerTimeout, rightShooterContext);
        }
    }   //rightVelTriggerCallback

    /**
     * This method starts manual shooting at the specified location.
     *
     * @param shootParamsTable specifies the shooting table to use.
     * @param entryName specifies the shoot table entry by name.
     * @param autoStop specifies true to detect hopper empty and auto stop, false otherwise.
     */
    public void shootAt(TrcLookupTable shootParamsTable, String entryName, boolean autoStop)
    {
        TrcLookupTable.Entry shootParams = shootParamsTable.get(entryName);

        if (shootParams != null)
        {
            cancelAutoShoot();

            if (leftShooter != null)
            {
                leftShooterContext.autoStop = autoStop;
                leftShooter.aimShooter(
                    null, shootParams.outputs[0], null, 0.0, shootParams.outputs[1], null, 0.0,
                    this::shoot, leftShooterContext, null);
            }

            if (rightShooter != null)
            {
                rightShooterContext.autoStop = autoStop;
                rightShooter.aimShooter(
                    null, shootParams.outputs[0], null, 0.0, shootParams.outputs[1], null, 0.0,
                    this::shoot, rightShooterContext, null);
            }
        }
    }   //shootAt

    /**
     * This method is called when the timer has timed out and there is no more balls.
     *
     * @param context specifies the ShooterContext object.
     * @param canceled specifies true if the timer is canceled, false otherwise.
     */
    private void velTriggerTimeout(Object context, boolean canceled)
    {
        ShooterContext shooterContext = (ShooterContext) context;
        // Stop everything.
        shooterContext.velTrigger.disableTrigger();
        shooterContext.shooter.cancel();
        shooterContext.transfer.cancel();
        if (feeder != null) feeder.cancel();
        if (shooterContext.completionEvent != null)
        {
            shooterContext.completionEvent.signal();
            shooterContext.completionEvent = null;
        }
    }   //velTriggerTimeout

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        if (leftShooter != null) leftShooter.cancel();
        if (rightShooter != null) rightShooter.cancel();
        if (leftTransfer != null) leftTransfer.cancel();
        if (rightTransfer != null) rightTransfer.cancel();
        if (feeder != null) feeder.cancel();
        stopTilt();

        if (leftShooterContext != null)
        {
            leftShooterContext.timer.cancel();
            leftShooterContext.velTrigger.disableTrigger();
        }
        if (rightShooterContext != null)
        {
            rightShooterContext.timer.cancel();
            rightShooterContext.velTrigger.disableTrigger();
        }
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @SuppressWarnings("unused")
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        if (leftShooter != null && leftShooter.tiltMotor != null)
        {
            tracer.traceInfo(instanceName, "ZeroCalibrate left shooter.");
            leftTiltZeroCalCallbackEvent.clear();
            leftTiltZeroCalCallbackEvent.setCallback(this::zeroCalCallback, completionEvent);
            leftShooter.tiltMotor.zeroCalibrate(
                owner, Params.TILT_ZERO_CAL_POWER, leftTiltZeroCalCallbackEvent, Params.TILT_ZERO_CAL_TIMEOUT);
            // leftShooter.tiltMotor.resetPosition(false);
            // leftTiltZeroCalCallbackEvent.signal();
        }
        else
        {
            // There is no left tilter, pretend its zero cal is done.
            leftTiltZeroCalCallbackEvent.signal();
        }

        if (rightShooter != null && rightShooter.tiltMotor != null)
        {
            tracer.traceInfo(instanceName, "ZeroCalibrate right shooter.");
            rightTiltZeroCalCallbackEvent.clear();
            rightTiltZeroCalCallbackEvent.setCallback(this::zeroCalCallback, completionEvent);
            rightShooter.tiltMotor.zeroCalibrate(
                owner, Params.TILT_ZERO_CAL_POWER, rightTiltZeroCalCallbackEvent, Params.TILT_ZERO_CAL_TIMEOUT);
            // rightShooter.tiltMotor.resetPosition(false);
            // rightTiltZeroCalCallbackEvent.signal();
        }
        else
        {
            // There is no right tilter, pretend its zero cal is done.
            rightTiltZeroCalCallbackEvent.signal();
        }

        if (turret != null && !Params.TURRET_HAS_ABS_ENC)
        {
            tracer.traceInfo(instanceName, "ZeroCalibrate turret.");
            turretZeroCalCallbackEvent.clear();
            turretZeroCalCallbackEvent.setCallback(
                (ctxt, canceled) ->
                {
                    TrcEvent event = (TrcEvent) ctxt;
                    if (!canceled)
                    {
                        turretZeroCalibrated = true;
                        TrcRobot.RunMode runMode = TrcRobot.getRunMode();
                        FrcAuto.AutoStartPos startPos =
                            runMode == TrcRobot.RunMode.AUTO_MODE ? FrcAuto.autoChoices.startPos : null;
                        double turretTargetPos =
                            startPos != null && startPos == AutoStartPos.START_POS_CENTER? -180.0: 0.0;
                        // Fire and forget.
                        turret.setPosition(owner, 0.0, turretTargetPos, true, Params.TURRET_POWER_LIMIT, null, 0.0);
                        if (event != null)
                        {
                            zeroCalCallback(event, false);
                        }
                    }
                    else if (event != null)
                    {
                        event.cancel();
                    }
                }, completionEvent);
            turret.zeroCalibrate(
                owner, Params.TURRET_ZERO_CAL_POWER, turretZeroCalCallbackEvent, Params.TURRET_ZERO_CAL_TIMEOUT);
        }
    }   //zeroCalibrate

    /**
     * This method is called when the tilter of either shooter and the turret have completed zero calibration.
     *
     * @param context specifies the zero calibration completion event.
     * @param canceled specifies true if zero cal is canceled, false otherwise.
     */
    private void zeroCalCallback(Object context, boolean canceled)
    {
        TrcEvent completionEvent = (TrcEvent) context;

        if (!canceled)
        {
            if (completionEvent != null && leftTiltZeroCalCallbackEvent.isSignaled() &&
                rightTiltZeroCalCallbackEvent.isSignaled() && turretZeroCalCallbackEvent.isSignaled())
            {
                // Signal completion only if all have completed their zero cal.
                completionEvent.signal();
            }
        }
        else if (completionEvent != null)
        {
            completionEvent.cancel();
        }
    }   //zeroCalCallback

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // Retract hood, fire and forget.
        stopTilt();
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
            case ToggleGoalTracking:
                if (isGoalTrackingEnabled())
                {
                    disableGoalTracking();
                }
                else
                {
                    enableGoalTracking(true, false, true, false);
                }
                tracer.traceInfo(instanceName, ">>>>> GoalTracking=" + isGoalTrackingEnabled());
                break;

            case SetAutoShoot:
                if (robot.autoShootTask != null)
                {
                    if (pressed && !robot.autoShootTask.isActive())
                    {
                        robot.autoShootTask.autoShoot(null, null, false, false, isGoalTrackingEnabled());
                    }
                    else
                    {
                        robot.autoShootTask.cancel();
                        resetState();
                    }
                }
                break;

            case SetManualShoot:
                if (pressed)
                {
                    shootAt(hubShootParamsTable, HUB_SHOOT_POINT, false);
                }
                else
                {
                    cancel();
                }
                break;

            case SetManualFeed:
                if (pressed)
                {
                    if (feeder != null) feeder.setPower(Params.FEEDER_FORWARD_POWER);
                    if (leftTransfer != null) leftTransfer.intake();
                    if (rightTransfer != null) rightTransfer.intake();
                }
                else
                {
                    if (feeder != null) feeder.cancel();
                    cancelTransfers();
                }
                break;

            case SetUnjam:
                if (pressed)
                {
                    if (leftShooter != null) leftShooter.shootMotor1.setPower(-0.2);
                    if (rightShooter != null) rightShooter.shootMotor1.setPower(-0.2);
                    if (leftTransfer != null) leftTransfer.setPower(-0.5);
                    if (rightTransfer != null) rightTransfer.setPower(-0.5);
                    if (feeder != null) feeder.setPower(-0.5);
                }
                else
                {
                    if (leftShooter != null) leftShooter.cancel();
                    if (rightShooter != null) rightShooter.cancel();
                    cancelTransfers();
                    if (feeder != null) feeder.cancel();
                }
                break;

            case SetFeederForward:
            case SetFeederReverse:
                if (feeder != null)
                {
                    if (pressed)
                    {
                        feeder.setPower(
                            action == ButtonAction.SetFeederForward?
                                Params.FEEDER_FORWARD_POWER: Params.FEEDER_REVERSE_POWER);
                    }
                    else
                    {
                        feeder.cancel();
                    }
                }
                break;

            case SetTransferIntake:
                if (pressed)
                {
                    if (leftTransfer != null) leftTransfer.intake(Params.TRANSFER_INTAKE_POWER);
                    if (rightTransfer != null) rightTransfer.intake(Params.TRANSFER_INTAKE_POWER);
                }
                else
                {
                    cancelTransfers();
                }
                break;

            case SetTransferEject:
                if (pressed)
                {
                    if (leftTransfer != null) leftTransfer.eject(Params.TRANSFER_EJECT_POWER);
                    if (rightTransfer != null) rightTransfer.eject(Params.TRANSFER_EJECT_POWER);
                }
                else
                {
                    cancelTransfers();
                }
                break;
        }
    }   //subsystemAction

    /**
     * This method cancels the left and right transfers.
     */
    private void cancelTransfers()
    {
        if (leftTransfer != null) leftTransfer.cancel();
        if (rightTransfer != null) rightTransfer.cancel();
    }   //cancelTransfers

    /**
     * This method performs an analog action.
     *
     * @param action specifies the analog action to perform.
     * @param inputs specifies the values of the analog controls in the order described by the action.
     */
    @Override
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        // Only when the stick has moved, so a stick at rest doesn't stop goal tracking.
        switch (action)
        {
            case Pan:
                double panPower = inputs[0]*Params.TURRET_POWER_LIMIT;

                if (turret != null && panPower != prevPanPower)
                {
                    turret.setPidPower(
                        panPower, Params.TURRET_POWER_LIMIT, Params.TURRET_MIN_POS, Params.TURRET_MAX_POS, true);
                    prevPanPower = panPower;
                }
                break;

            case ManualPan:
                double manualPanPower = inputs[0]*Params.TURRET_POWER_LIMIT;

                if (turret != null && manualPanPower != prevManualPanPower)
                {
                    turret.setPower(manualPanPower);
                    prevManualPanPower = manualPanPower;
                }
                break;

            case Tilt:
                double tiltPower = inputs[0]*Params.TILT_POWER_LIMIT;

                if (tiltPower != prevTiltPower)
                {
                    if (leftShooter != null) setTiltPower(leftShooter.tiltMotor, tiltPower, true);
                    if (rightShooter != null) setTiltPower(rightShooter.tiltMotor, tiltPower, true);
                    prevTiltPower = tiltPower;
                }
                break;

            case ManualTilt:
                double manualTiltPower = inputs[0]*Params.TILT_POWER_LIMIT;

                if (manualTiltPower != prevManualTiltPower)
                {
                    if (leftShooter != null) setTiltPower(leftShooter.tiltMotor, manualTiltPower, false);
                    if (rightShooter != null) setTiltPower(rightShooter.tiltMotor, manualTiltPower, false);
                    prevManualTiltPower = manualTiltPower;
                }
                break;
        }
    }   //subsystemControl

    /**
     * This method sets the power of a tilt motor.
     *
     * @param tiltMotor specifies the tilt motor, can be null if the shooter has no tilt.
     * @param power specifies the motor power.
     * @param usePidControl specifies true to use PID control, which stops the tilt at the ends of its range and holds
     *        its position when the power is 0, false to only set the power.
     */
    private void setTiltPower(TrcMotor tiltMotor, double power, boolean usePidControl)
    {
        if (tiltMotor != null)
        {
            if (usePidControl)
            {
                tiltMotor.setPidPower(
                    power, Params.TILT_POWER_LIMIT, Params.TILT_MIN_POS, Params.TILT_MAX_POS, true);
            }
            else
            {
                tiltMotor.setPower(power);
            }
        }
    }   //setTiltPower

    /**
     * This method is called to move the tune item if the subsystem owns it. The flywheels run at the tune target in RPM
     * (SUBSYSTEM_NAME for both of them), the transfers and the feeder have no target. The tilts and the turret move to
     * the tune target or to the next preset.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        boolean start = action == TuneAction.GoToTarget;
        boolean stop = action == TuneAction.Stop;

        if (tuneItemName.equalsIgnoreCase(SUBSYSTEM_NAME))
        {
            if (start) setFlywheelRPM(getTuneTarget(), getTuneTarget());
            else if (stop) stopFlywheel();
        }
        else if (tuneItemName.equalsIgnoreCase(Params.LSHOOTER_PRIMARY_MOTOR_NAME) && leftShooter != null)
        {
            if (start) leftShooter.setShootMotorRPM(getTuneTarget(), null);
            else if (stop) leftShooter.stopShootMotors();
        }
        else if (tuneItemName.equalsIgnoreCase(Params.RSHOOTER_PRIMARY_MOTOR_NAME) && rightShooter != null)
        {
            if (start) rightShooter.setShootMotorRPM(getTuneTarget(), null);
            else if (stop) rightShooter.stopShootMotors();
        }
        else if (tuneItemName.equalsIgnoreCase(Params.LTRANSFER_MOTOR_NAME) && leftTransfer != null)
        {
            if (start) leftTransfer.autoIntake(null);
            else if (stop) leftTransfer.cancel();
        }
        else if (tuneItemName.equalsIgnoreCase(Params.RTRANSFER_MOTOR_NAME) && rightTransfer != null)
        {
            if (start) rightTransfer.autoIntake(null);
            else if (stop) rightTransfer.cancel();
        }
        else if (tuneItemName.equalsIgnoreCase(Params.FEEDER_MOTOR_NAME) && feeder != null)
        {
            if (start) feeder.setPower(1.0);
            else if (stop) feeder.setPower(0.0);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.LTILT_MOTOR_NAME) && leftShooter != null &&
                 leftShooter.tiltMotor != null)
        {
            tunePositionMotor(
                action, leftShooter.tiltMotor, Params.TILT_MIN_POS, Params.TILT_MAX_POS, Params.TILT_POWER_LIMIT);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.RTILT_MOTOR_NAME) && rightShooter != null &&
                 rightShooter.tiltMotor != null)
        {
            tunePositionMotor(
                action, rightShooter.tiltMotor, Params.TILT_MIN_POS, Params.TILT_MAX_POS, Params.TILT_POWER_LIMIT);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.TURRET_MOTOR_NAME) && turret != null)
        {
            tunePositionMotor(
                action, turret, Params.TURRET_MIN_POS, Params.TURRET_MAX_POS, Params.TURRET_POWER_LIMIT);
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
        if (leftShooter != null)
        {
            leftRpmEntry.append(leftShooter.getShootMotor1RPM());
            leftTargetRpmEntry.append(leftShooter.getShootMotor1TargetRPM());
            if (leftShooter.tiltMotor != null) leftTiltEntry.append(leftShooter.tiltMotor.getPosition());
        }

        if (rightShooter != null)
        {
            rightRpmEntry.append(rightShooter.getShootMotor1RPM());
            rightTargetRpmEntry.append(rightShooter.getShootMotor1TargetRPM());
            if (rightShooter.tiltMotor != null) rightTiltEntry.append(rightShooter.tiltMotor.getPosition());
        }

        if (turret != null)
        {
            turretEntry.append(getTurretPosition());
            turretTargetEntry.append(turret.getPidTarget());
        }

        if (feeder != null)
        {
            feederPowerEntry.append(feeder.getPower());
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
        if (dashboard.getBoolean(Dashboard.DBKEY_SHOOTER_SHOW_STATUS, RobotParams.Preferences.showShooterStatus))
        {
            if (slowLoop)
            {
                TrcMotor motor;

                if (leftShooter != null)
                {
                    motor = leftShooter.getShootMotor1();
                    dashboard.putNumber(Dashboard.DBKEY_LSHOOTER_POWER, leftShooter.getShootMotor1Power());
                    dashboard.putNumber(Dashboard.DBKEY_LSHOOTER_CURRENT, leftShooter.getShootMotor1Current());
                    dashboard.putNumber(Dashboard.DBKEY_LSHOOTER_RPM, leftShooter.getShootMotor1RPM());
                    dashboard.putNumber(Dashboard.DBKEY_LSHOOTER_TARGET_RPM, leftShooter.getShootMotor1TargetRPM());
                    motor = leftShooter.getTiltMotor();
                    if (motor != null)
                    {
                        dashboard.putNumber(Dashboard.DBKEY_LTILT_POWER, motor.getPower());
                        dashboard.putNumber(Dashboard.DBKEY_LTILT_CURRENT, motor.getCurrent());
                        dashboard.putNumber(Dashboard.DBKEY_LTILT_POS, motor.getPosition());
                        dashboard.putNumber(Dashboard.DBKEY_LTILT_TARGET, motor.getPidTarget());
                    }
                    if (leftTransfer != null)
                    {
                        dashboard.putNumber(Dashboard.DBKEY_LXFER_POWER, leftTransfer.motor.getPower());
                        dashboard.putNumber(Dashboard.DBKEY_LXFER_CURRENT, leftTransfer.motor.getCurrent());
                        dashboard.putBoolean(Dashboard.DBKEY_LXFER_SENSOR, leftTransfer.getBackSensorState());
                        dashboard.putBoolean(Dashboard.DBKEY_LXFER_ACTIVE, leftTransfer.isActive());
                    }
                }

                if (rightShooter != null)
                {
                    motor = rightShooter.getShootMotor1();
                    dashboard.putNumber(Dashboard.DBKEY_RSHOOTER_POWER, rightShooter.getShootMotor1Power());
                    dashboard.putNumber(Dashboard.DBKEY_RSHOOTER_CURRENT, rightShooter.getShootMotor1Current());
                    dashboard.putNumber(Dashboard.DBKEY_RSHOOTER_RPM, rightShooter.getShootMotor1RPM());
                    dashboard.putNumber(Dashboard.DBKEY_RSHOOTER_TARGET_RPM, rightShooter.getShootMotor1TargetRPM());
                    motor = rightShooter.getTiltMotor();
                    if (motor != null)
                    {
                        dashboard.putNumber(Dashboard.DBKEY_RTILT_POWER, motor.getPower());
                        dashboard.putNumber(Dashboard.DBKEY_RTILT_CURRENT, motor.getCurrent());
                        dashboard.putNumber(Dashboard.DBKEY_RTILT_POS, motor.getPosition());
                        dashboard.putNumber(Dashboard.DBKEY_RTILT_TARGET, motor.getPidTarget());
                    }
                    if (rightTransfer != null)
                    {
                        dashboard.putNumber(Dashboard.DBKEY_RXFER_POWER, rightTransfer.motor.getPower());
                        dashboard.putNumber(Dashboard.DBKEY_RXFER_CURRENT, rightTransfer.motor.getCurrent());
                        dashboard.putBoolean(Dashboard.DBKEY_RXFER_SENSOR, rightTransfer.getBackSensorState());
                        dashboard.putBoolean(Dashboard.DBKEY_RXFER_ACTIVE, rightTransfer.isActive());
                    }
                }

                if (turret != null)
                {
                    dashboard.putNumber(Dashboard.DBKEY_TURRET_POWER, turret.getPower());
                    dashboard.putNumber(Dashboard.DBKEY_TURRET_CURRENT, turret.getCurrent());
                    dashboard.putNumber(Dashboard.DBKEY_TURRET_POS, getTurretPosition());
                    dashboard.putNumber(Dashboard.DBKEY_TURRET_TARGET, turret.getPidTarget());
                }

                if (feeder != null)
                {
                    dashboard.putNumber(Dashboard.DBKEY_FEEDER_POWER, feeder.getPower());
                    dashboard.putNumber(Dashboard.DBKEY_FEEDER_CURRENT, feeder.getCurrent());
                }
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
        if (tuneItemName.equalsIgnoreCase(Params.LSHOOTER_PRIMARY_MOTOR_NAME) && leftShooter != null)
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.LSHOOTER_MOTOR_PID_KP, Params.LSHOOTER_MOTOR_PID_KI, Params.LSHOOTER_MOTOR_PID_KD,
                        Params.LSHOOTER_MOTOR_PID_KF, Params.LSHOOTER_MOTOR_PID_IZONE)
                    .setFFCoefficients(
                        Params.LSHOOTER_MOTOR_FF_KS, Params.LSHOOTER_MOTOR_FF_KV, Params.LSHOOTER_MOTOR_FF_KA)
                    .setPidControlParams(Params.SHOOTER_PID_TOLERANCE_RPM, Params.SHOOTER_SOFTWARE_PID_ENABLED),
                0.0, leftShooter::getShootMotor1RPM, leftShooter::getShootMotor1TargetRPM);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.RSHOOTER_PRIMARY_MOTOR_NAME) && rightShooter != null)
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.RSHOOTER_MOTOR_PID_KP, Params.RSHOOTER_MOTOR_PID_KI, Params.RSHOOTER_MOTOR_PID_KD,
                        Params.RSHOOTER_MOTOR_PID_KF, Params.RSHOOTER_MOTOR_PID_IZONE)
                    .setFFCoefficients(
                        Params.RSHOOTER_MOTOR_FF_KS, Params.RSHOOTER_MOTOR_FF_KV, Params.RSHOOTER_MOTOR_FF_KA)
                    .setPidControlParams(Params.SHOOTER_PID_TOLERANCE_RPM, Params.SHOOTER_SOFTWARE_PID_ENABLED),
                0.0, rightShooter::getShootMotor1RPM, rightShooter::getShootMotor1TargetRPM);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.LTILT_MOTOR_NAME) && leftShooter != null &&
                 leftShooter.tiltMotor != null)
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.LTILT_MOTOR_PID_KP, Params.LTILT_MOTOR_PID_KI, Params.LTILT_MOTOR_PID_KD,
                        Params.LTILT_MOTOR_PID_KF, Params.LTILT_MOTOR_PID_IZONE)
                    .setPidControlParams(Params.TILT_PID_TOLERANCE, Params.TILT_SOFTWARE_PID_ENABLED),
                leftShooter.tiltMotor.getPosition(), leftShooter.tiltMotor::getPosition, leftShooter.tiltMotor::getPidTarget);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.RTILT_MOTOR_NAME) && rightShooter != null &&
                 rightShooter.tiltMotor != null)
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.RTILT_MOTOR_PID_KP, Params.RTILT_MOTOR_PID_KI, Params.RTILT_MOTOR_PID_KD,
                        Params.RTILT_MOTOR_PID_KF, Params.RTILT_MOTOR_PID_IZONE)
                    .setPidControlParams(Params.TILT_PID_TOLERANCE, Params.TILT_SOFTWARE_PID_ENABLED),
                rightShooter.tiltMotor.getPosition(), rightShooter.tiltMotor::getPosition, rightShooter.tiltMotor::getPidTarget);
        }
        else if (tuneItemName.equalsIgnoreCase(Params.TURRET_MOTOR_NAME) && turret != null)
        {
            putTuneParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(
                        Params.TURRET_MOTOR_PID_KP, Params.TURRET_MOTOR_PID_KI, Params.TURRET_MOTOR_PID_KD,
                        Params.TURRET_MOTOR_PID_KF, Params.TURRET_MOTOR_PID_IZONE)
                    .setPidControlParams(Params.TURRET_PID_TOLERANCE, Params.TURRET_SOFTWARE_PID_ENABLED),
                getTurretPosition(), this::getTurretPosition, turret::getPidTarget);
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

            if (subsystemName.equalsIgnoreCase(Params.LSHOOTER_PRIMARY_MOTOR_NAME) && leftShooter != null)
            {
                // Adjust shooter tolerance to RPS.
                pidParams.pidTolerance /= 60.0;
                leftShooter.shootMotor1.setVelocityPidParameters(pidParams, null);
                foundMatch = true;
            }
            else if (subsystemName.equalsIgnoreCase(Params.RSHOOTER_PRIMARY_MOTOR_NAME) && rightShooter != null)
            {
                // Adjust shooter tolerance to RPS.
                pidParams.pidTolerance /= 60.0;
                rightShooter.shootMotor1.setVelocityPidParameters(pidParams, null);
                foundMatch = true;
            }
            else if (subsystemName.equalsIgnoreCase(Params.LTILT_MOTOR_NAME) && leftShooter != null &&
                     leftShooter.tiltMotor != null)
            {
                leftShooter.tiltMotor.setPositionPidParameters(pidParams, null);
                applyTuneProfile(leftShooter.tiltMotor);
                foundMatch = true;
            }
            else if (subsystemName.equalsIgnoreCase(Params.RTILT_MOTOR_NAME) && rightShooter != null &&
                     rightShooter.tiltMotor != null)
            {
                rightShooter.tiltMotor.setPositionPidParameters(pidParams, null);
                applyTuneProfile(rightShooter.tiltMotor);
                foundMatch = true;
            }
            else if (subsystemName.equalsIgnoreCase(Params.TURRET_MOTOR_NAME) && turret != null)
            {
                turret.setPositionPidParameters(pidParams, null);
                applyTuneProfile(turret);
                foundMatch = true;
            }

            if (foundMatch)
            {
                tracer.traceInfo(instanceName, "Tune %s: PidParams=%s", subsystemName, pidParams);
            }
        }
    }   //updateParamsFromDashboard

}   //class Shooter
