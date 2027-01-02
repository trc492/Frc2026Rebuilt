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

import com.ctre.phoenix6.StatusCode;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.PathConstraints;

import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

import java.io.IOException;

import frclib.drivebase.FrcRobotBase;
import frclib.drivebase.FrcRobotBase.LEDInfo;
import frclib.drivebase.FrcSwerveBase.SteerEncoderMode;
import frclib.drivebase.FrcSwerveBase;
import frclib.motor.FrcCANTalonFX;
import frclib.motor.FrcMotorActuator.MotorType;
import frclib.robotcore.FrcRobot;
import frclib.sensor.FrcEncoder.EncoderType;
import pathinglib.PathPlannerSearch;
import pathinglib.PathingMgr;
import pathinglib.TrajectoryDrive;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.RobotParams.HwConfig;
import teamcode.vision.Vision;
import trclib.controller.TrcPidController;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcWheelOdometry;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcEncoder;
import trclib.simulation.TrcSimulator;
import trclib.subsystem.TrcDriveSubsystem;

/**
 * This class creates the appropriate Robot Drive Base according to the specified robot type.
 */
public class DriveBase extends TrcDriveSubsystem
{
    public static final String SUBSYSTEM_NAME = "DriveBase";
    private static final boolean NEED_ZERO_CAL = false;

    /**
     * When the season starts, the competition robot may not be ready for programmers. It's crucial to save time by
     * developing code on robots of previous seasons. By adding previous robots to the list of RobotType, one can
     * easily switch the code to handle different robots.
     */
    public enum RobotType
    {
        // Generic Swerve Drive Base Robot
        RebuiltRobot,
        VisionOnly
    }   //enum RobotType

    /**
     * This class contains the Rebuilt Robot Parameters.
     */
    public static class RebuiltRobotInfo extends FrcSwerveBase.SwerveInfo
    {
        public static final String[] STEER_MOTOR_NAMES          =
            {"flSteerMotor", "frSteerMotor", "blSteerMotor", "brSteerMotor"};
        private static final double DRIVE_WHEEL_DIAMETER        = 3.885547663;  // inches
        private static final double DRIVE_MOTOR_GEAR_RATIO      = 5.51;
        private static final double STEER_MOTOR_GEAR_RATIO      = 468.0/35.1;
        private static final double ROBOT_WIDTH                 = 34.0;         // inches, with bumpers
        private static final double ROBOT_LENGTH                = 34.0;         // inches, with bumpers
        private static final double WHEEL_BASE_WIDTH            = 22.249;
        private static final double WHEEL_BASE_LENGTH           = 22.249;
        // maxVel:184.4, maxAcc: 6845.1, maxDecel: 14318.0, turnVel: 423.4
        private static final double MAX_WHEEL_VELOCITY          = 175.0;        // inches per second
        private static final double MAX_TURN_VELOCITY           = 400.0;        // degrees per second
        private static final double DRIVE_STATOR_CURRENT_LIMIT  = 55.0;         // amps
        // For the routes that are found during the match. Estimated, not measured on the robot.
        private static final double ROBOT_MASS                  = 60.0;         // kg, with battery and bumpers
        private static final double WHEEL_FRICTION              = 1.0;
        private static final double MAX_ROUTE_VELOCITY          = 130.0;        // inches per second
        private static final double MAX_ROUTE_ACCELERATION      = 130.0;        // inches per second squared
        private static final double MAX_ROUTE_TURN_VELOCITY     = 270.0;        // degrees per second
        private static final double MAX_ROUTE_TURN_ACCELERATION = 540.0;        // degrees per second squared
        // For the way of a moving robot back into its path. Tuned in simulation only.
        public static final double JOIN_ACCELERATION            = 300.0;        // inches per second squared
        private static final double JOIN_TURN_VELOCITY          = 270.0;        // degrees per second
        private static final double JOIN_TURN_ACCELERATION      = 1000.0;       // degrees per second squared
        //0.368615
        private static final TrcPidController.PidCoefficients driveMotorVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.18, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.FFCoefficients driveMotorVelFFCoeffs =
            new TrcPidController.FFCoefficients(0.25, 0.11, 0.0);
        private static final TrcPidController.PidCoefficients drivePidCoeffs =
            new TrcPidController.PidCoefficients(0.01, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.018, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients velPidCoeffs =
            new TrcPidController.PidCoefficients(0.0005, 0.0, 0.0, 0.09, 0.0);
        private static final TrcPidController.PidCoefficients steerPidCoeffs =
            new TrcPidController.PidCoefficients(52.87825, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.FFCoefficients steerFFCoeffs =
            new TrcPidController.FFCoefficients(0.0, 0.82872, 0.0);

        // Tuned in simulation only.
        public static final TrajectoryDrive.Params trajectoryDriveParams = new TrajectoryDrive.Params()
            .setGains(6.0, 5.0)
            .setAccelerationTime(0.05)
            .setMaxTurnVelocity(MAX_TURN_VELOCITY);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
            .setRobotDimensions(ROBOT_WIDTH, ROBOT_LENGTH, WHEEL_BASE_WIDTH, WHEEL_BASE_LENGTH)
            .setMaxWheelVelocity(MAX_WHEEL_VELOCITY)
            .setDriveVelocityControl(
                new TrcDriveBase.DriveVelocityParams()
                    .setPidCoefficients(driveMotorVelPidCoeffs)
                    .setFFCoefficients(driveMotorVelFFCoeffs)
                    .setVoltageGainEnabled(false)
                    .setSoftwarePidEnabled(false))
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(drivePidCoeffs, 0.5)
            .setYPidParams(drivePidCoeffs, 0.5)
            .setTurnPidParams(turnPidCoeffs, 0.5)
            .setPathVelocityPidParams(velPidCoeffs)
            .setMotionProfileParams(175.0, 210.0, 105.0);
        public static TrcSwerveDrive.SwerveParams swerveParams = new TrcSwerveDrive.SwerveParams()
            .setSteerMotorPidParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(steerPidCoeffs)
                    .setFFCoefficients(steerFFCoeffs)
                    .setPidControlParams(0.5, false));

        public RebuiltRobotInfo()
        {
            this.setMaxTurnVelocity(MAX_TURN_VELOCITY);
            this.setBaseParams(baseParams)
                .setPigeon2ImuInfo("Pigeon2", RobotParams.HwConfig.CANID_PIGEON2, RobotParams.HwConfig.CANBUS_CANIVORE)
                .setDriveMotorInfo(
                    MotorType.CanTalonFx, RobotParams.HwConfig.CANBUS_CANIVORE, null,
                    new String[] {"flDriveMotor", "frDriveMotor", "blDriveMotor", "brDriveMotor"},
                    new int[] {
                        HwConfig.CANID_FLDRIVE_MOTOR, HwConfig.CANID_FRDRIVE_MOTOR,
                        HwConfig.CANID_BLDRIVE_MOTOR, HwConfig.CANID_BRDRIVE_MOTOR},
                    new boolean[] {true, false, true, false})
                .setDriveMotorPosScale(DRIVE_WHEEL_DIAMETER * Math.PI / DRIVE_MOTOR_GEAR_RATIO)
                .setDriveBaseOdometry(base -> new TrcWheelOdometry(base.driveBase, base.imu))
                .setDriveMotorCurrentLimits(40.0, 45.0, 0.2, DRIVE_STATOR_CURRENT_LIMIT)
                .setPidRampRates(0.5, 0.5, 1.0)
                .setDriveRampRate(0.25, 0.02)
                .setPidStallDetectionEnabled(true)
                .setPidDriveParams(false)
                .setPurePursuitDriveParams(10.0, true, false)
                .setVisionInfo(Vision.leftShooterCamInfo, Vision.rightShooterCamInfo)
                .setIndicators(
                    new LEDInfo("LED", HwConfig.PWM_CHANNEL_LED, HwConfig.NUM_LEDS));
            this.setSwerveParams(swerveParams)
                .setSteerEncoderInfo(
                    EncoderType.CANCoder, RobotParams.HwConfig.CANBUS_CANIVORE,
                    new String[] {"flSteerEncoder", "frSteerEncoder", "blSteerEncoder", "brSteerEncoder"},
                    new int[] {
                        HwConfig.CANID_FLSTEER_ENCODER, HwConfig.CANID_FRSTEER_ENCODER,
                        HwConfig.CANID_BLSTEER_ENCODER, HwConfig.CANID_BRSTEER_ENCODER},
                    new boolean[] {false, false, false, false}, 1.0,
                    //new double[] {0.125977, 0.687500 , 0.880859 , 0.234863},
                    new double[] {0.126221, 0.35791015625, -0.456787, 0.233398},
                    //new double[] {0.000000, -0.353516, -0.000732, 0.001709},
                    SteerEncoderMode.CtreFusedCanCoder,
                    FrcRobot.getTeamFolderPath() + RobotParams.Robot.STEER_ZERO_CAL_FILE_NAME)
                .setSteerMotorInfo(
                    MotorType.CanTalonFx, RobotParams.HwConfig.CANBUS_CANIVORE, null,
                    STEER_MOTOR_NAMES,
                    new int[] {
                        HwConfig.CANID_FLSTEER_MOTOR, HwConfig.CANID_FRSTEER_MOTOR,
                        HwConfig.CANID_BLSTEER_MOTOR, HwConfig.CANID_BRSTEER_MOTOR},
                    new boolean[] {true, true, true, true})
                .setSteerPosScale(STEER_MOTOR_GEAR_RATIO, 360.0)
                .setSwerveModuleNames(new String[] {"flWheel", "frWheel", "blWheel", "brWheel"});
        }   //RebuiltRobotInfo

        /**
         * This method creates the description of the robot for PathPlanner. It is a method, so that PathPlanner is not
         * needed when it isn't used.
         *
         * @return robot configuration.
         */
        private static RobotConfig createPathPlannerConfig()
        {
            double x = UnitConversions.inchesToMeters(WHEEL_BASE_LENGTH/2.0);
            double y = UnitConversions.inchesToMeters(WHEEL_BASE_WIDTH/2.0);
            // Of a plate with the size of the robot and evenly spread mass.
            double inertia = ROBOT_MASS/12.0*(
                Math.pow(UnitConversions.inchesToMeters(ROBOT_LENGTH), 2.0) +
                Math.pow(UnitConversions.inchesToMeters(ROBOT_WIDTH), 2.0));
            double wheelRadius = UnitConversions.inchesToMeters(DRIVE_WHEEL_DIAMETER/2.0);
            DCMotor motor = DCMotor.getKrakenX60Foc(1).withReduction(DRIVE_MOTOR_GEAR_RATIO);

            return new RobotConfig(
                ROBOT_MASS, inertia,
                // Not MAX_WHEEL_VELOCITY: PathPlanner calculates the friction from this velocity and a full battery,
                // which would leave nothing for acceleration. MAX_ROUTE_VELOCITY limits the routes.
                new ModuleConfig(
                    wheelRadius, motor.freeSpeed*wheelRadius, WHEEL_FRICTION, motor, DRIVE_STATOR_CURRENT_LIMIT, 1),
                new Translation2d(x, y), new Translation2d(x, -y), new Translation2d(-x, y),
                new Translation2d(-x, -y));
        }   //createPathPlannerConfig

        /**
         * This method creates the limits of the routes that PathPlanner finds.
         *
         * @return limits for PathPlanner.
         */
        private static PathConstraints createPathPlannerConstraints()
        {
            return new PathConstraints(
                UnitConversions.inchesToMeters(MAX_ROUTE_VELOCITY),
                UnitConversions.inchesToMeters(MAX_ROUTE_ACCELERATION),
                Math.toRadians(MAX_ROUTE_TURN_VELOCITY), Math.toRadians(MAX_ROUTE_TURN_ACCELERATION));
        }   //createPathPlannerConstraints

    }   //class RebuiltRobotInfo

    /**
     * This class contains the VisionOnly Parameters. This is for tuning vision with only the robot controller and no
     * robot.
     */
    public static class VisionOnlyInfo extends FrcRobotBase.RobotInfo
    {
        public VisionOnlyInfo()
        {
            this.setVisionInfo(Vision.leftShooterCamInfo, Vision.rightShooterCamInfo);
        }   //VisionOnlyInfo
    }   //class VisionOnlyInfo

    // The climber is at the back of the robot, so it backs up to the tower.
    private static final TrcPose2d CLIMB_APPROACH_OFFSET = new TrcPose2d(24.0, 0.0, 0.0);
    private static final double ALIGN_TIMEOUT = 10.0;       // in seconds

    private final Robot robot;
    private final FrcRobotBase.RobotInfo robotInfo;
    private final FrcRobotBase robotBase;
    private boolean aligning = false;
    private boolean sticksReleased = false;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object.
     */
    public DriveBase(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;

        switch (RobotParams.Preferences.robotType)
        {
            case RebuiltRobot:
                robotInfo = new RebuiltRobotInfo();
                robotBase = RobotParams.Preferences.useDriveBase? new FrcSwerveBase((RebuiltRobotInfo) robotInfo): null;
                break;

            case VisionOnly:
                robotInfo = new VisionOnlyInfo();
                robotBase = null;
                break;

            default:
                robotInfo = null;
                robotBase = null;
                break;
        }
        configureRobotDrive();
        if (robotBase != null)
        {
            FrcSwerveBase swerveBase = robotBase instanceof FrcSwerveBase? (FrcSwerveBase) robotBase: null;

            setDriveBase(
                robotBase.driveBase, robotInfo.baseParams, robotBase.purePursuitDrive, robotBase.pidDrive,
                robotBase.imu, swerveBase != null? swerveBase.steerEncoders: null,
                swerveBase != null? swerveBase.steerCalibration: null);
        }
    }   //DriveBase

    /**
     * This method creates the object that drives planned trajectories and finds a way during the match. If the map of
     * the field can't be read, it only drives planned trajectories.
     *
     * @param instanceName specifies the instance name.
     * @param driveBase specifies the drive base.
     * @param trajectoryDrive specifies the object that drives the trajectories.
     * @param params specifies the parameters, see createPathingParams.
     * @return created object.
     */
    public static PathingMgr createPathingMgr(
        String instanceName, TrcDriveBase driveBase, TrajectoryDrive trajectoryDrive, PathingMgr.Params params)
    {
        PathPlannerSearch routePlanner = null;

        try
        {
            routePlanner = new PathPlannerSearch(
                instanceName + ".search", RebuiltRobotInfo.createPathPlannerConfig(),
                RebuiltRobotInfo.createPathPlannerConstraints());
        }
        catch (IOException e)
        {
            TrcDbgTrace.globalTraceErr(instanceName, "Finding a way is turned off: " + e.getMessage());
        }

        return new PathingMgr(instanceName, driveBase, trajectoryDrive, routePlanner, params);
    }   //createPathingMgr

    /**
     * This method creates the parameters of a PathingMgr for this robot.
     *
     * @param joinAcceleration specifies how hard the robot turns back into its path in inches per second squared.
     * @return created parameters.
     */
    public static PathingMgr.Params createPathingParams(double joinAcceleration)
    {
        return new PathingMgr.Params().setJoinLimits(
            joinAcceleration, Math.hypot(RebuiltRobotInfo.WHEEL_BASE_WIDTH, RebuiltRobotInfo.WHEEL_BASE_LENGTH)/2.0,
            RebuiltRobotInfo.JOIN_TURN_VELOCITY, RebuiltRobotInfo.JOIN_TURN_ACCELERATION);
    }   //createPathingParams

    /**
     * This method drives to the closer climb position of our alliance while the driver holds a button. It ends when the
     * robot is there. It needs a PathingMgr.
     */
    public void startClimbAlign()
    {
        TrcPose2d robotPose = robotBase.driveBase.getFieldPosition();
        TrcPose2d depotPose = robot.adjustPoseByAlliance(
            FrcAuto.autoChoices.alliance, RobotParams.Game.BLUE_DEPOT_CLIMB_POSE);
        TrcPose2d outpostPose = robot.adjustPoseByAlliance(
            FrcAuto.autoChoices.alliance, RobotParams.Game.BLUE_OUTPOST_CLIMB_POSE);

        sticksReleased = false;
        aligning = robot.pathingMgr.alignToPose(
            null, robotPose.distanceTo(depotPose) < robotPose.distanceTo(outpostPose)? depotPose: outpostPose,
            CLIMB_APPROACH_OFFSET, null, ALIGN_TIMEOUT);
    }   //startClimbAlign

    /**
     * This method ends what startClimbAlign is doing, so that the driver can drive again.
     */
    public void cancelClimbAlign()
    {
        if (aligning)
        {
            aligning = false;
            robot.pathingMgr.cancel();
        }
    }   //cancelClimbAlign

    /**
     * This method returns the created RobotInfo object.
     *
     * @return created robot info.
     */
    public FrcRobotBase.RobotInfo getRobotInfo()
    {
        return robotInfo;
    }   //getRobotInfo

    /**
     * This method returns the created RobotBase object.
     *
     * @return created robot drive.
     */
    public FrcRobotBase getRobotBase()
    {
        return robotBase;
    }   //getRobotBase

    /**
     * This method configures robotDrive with implementation details.
     */
    private void configureRobotDrive()
    {
        if (robotBase != null)
        {
            if (robotBase instanceof FrcSwerveBase)
            {
                FrcSwerveBase swerveBase = (FrcSwerveBase) robotBase;
                FrcSwerveBase.SwerveInfo swerveInfo = (FrcSwerveBase.SwerveInfo) robotInfo;
                // Prevent Krakens from browning out.
                for (int i = 0; i < swerveInfo.driveMotorNames.length; i++)
                {
                    swerveBase.driveMotors[i].setCloseLoopRampRate(robotInfo.driveCloseLoopRampRate);
                    swerveBase.driveMotors[i].setCurrentLimit(
                        robotInfo.driveMotorCurrentLimit, robotInfo.driveMotorCurrentTriggerThreshold,
                        robotInfo.driveMotorCurrentTriggerPeriod);
                    swerveBase.driveMotors[i].setStatorCurrentLimit(robotInfo.driveMotorStatorCurrentLimit);
                    if (swerveBase.driveMotors[i] instanceof FrcCANTalonFX)
                    {
                        FrcCANTalonFX driveMotor = (FrcCANTalonFX) swerveBase.driveMotors[i];
                        driveMotor.setFOCEnabled(true);
                    }
                }

                for (int i = 0; i < swerveInfo.steerEncoderNames.length; i++)
                {
                    if (swerveInfo.steerEncoderMode == SteerEncoderMode.SyncToMotorEncoder &&
                        !TrcSimulator.isHardwareSimulated())
                    {
                        // Simulated steer motors start in sync, all wheels point forward.
                        // Sync absolute encoders to steer motor internal encoders.
                        syncSteerEncoder((FrcSwerveBase.SwerveInfo) robotInfo, i);
                    }
                    else if ((swerveInfo.steerEncoderMode == SteerEncoderMode.CtreFusedCanCoder ||
                              swerveInfo.steerEncoderMode == SteerEncoderMode.CtreSyncCanCoder) &&
                             swerveBase.steerMotors[i] instanceof FrcCANTalonFX)
                    {
                        // FrcSwerveBase configures the CANcoder zeros and the TalonFX feedback.
                        ((FrcCANTalonFX) swerveBase.steerMotors[i]).setFOCEnabled(true);
                    }
                }
            }
        }
    }   //configureRobotDrive

    /**
     * This method reads the absolute steering encoder and synchronize the steering motor encoder with it.
     *
     * @param swerveInfo specifies the swerve drive parameters.
     * @param index specifies the swerve module index.
     */
    private void syncSteerEncoder(FrcSwerveBase.SwerveInfo swerveInfo, int index)
    {
        // Note this method is implementation specific. If your implementation is not with an absolute encoder that
        // syncs with a TalonFX motor, you need to modify this method accordingly.
        FrcSwerveBase swerveBase = (FrcSwerveBase) robotBase;
        TrcEncoder steerEncoder = swerveBase.steerEncoders[index];
        FrcCANTalonFX steerMotor = (FrcCANTalonFX)swerveBase.steerMotors[index];
        // getPosition returns a value in the range of 0 to 1.0 of one revolution.
        double motorEncoderPos = steerEncoder.getScaledPosition() * swerveInfo.steerGearRatio;
        StatusCode statusCode = steerMotor.motor.setPosition(motorEncoderPos);

        if (statusCode != StatusCode.OK)
        {
            TrcDbgTrace.globalTraceWarn(
                instanceName,
                swerveInfo.swerveModuleNames[index] + ": TalonFx.setPosition failed (code=" + statusCode +
                ", pos=" + motorEncoderPos + ").");
        }

        double actualEncoderPos = steerMotor.motor.getPosition().getValueAsDouble();
        if (Math.abs(motorEncoderPos - actualEncoderPos) > 0.1)
        {
            TrcDbgTrace.globalTraceWarn(
                instanceName,
                swerveInfo.swerveModuleNames[index] +
                ": Steer encoder out-of-sync (expected=" + motorEncoderPos + ", actual=" + actualEncoderPos + ")");
        }
    }   //syncSteerEncoder

    //
    // Overrides TrcDriveSubsystem methods.
    //

    /**
     * This method returns the field heading that faces away from the driver.
     *
     * @return field heading in degrees.
     */
    @Override
    protected double getDriverForwardHeading()
    {
        // Heading 0 faces the red alliance wall.
        return FrcAuto.autoChoices.alliance == Alliance.BLUE? 0.0: 180.0;
    }   //getDriverForwardHeading

    /**
     * This method is called when the drive orientation was set. It shows the orientation on the LED.
     *
     * @param orientation specifies the drive orientation.
     */
    @Override
    protected void onDriveOrientationSet(DriveOrientation orientation)
    {
        if (robot.ledIndicator != null)
        {
            robot.ledIndicator.setDriveOrientation(orientation);
        }
    }   //onDriveOrientationSet

    /**
     * This method is called to drive the robot with the sticks. A driver who moves them gets the control back from
     * startClimbAlign. They may still be moved from before when it starts, so they must have been released once.
     *
     * @param action specifies the analog action.
     * @param inputs specifies the values of the sticks.
     */
    @Override
    public void subsystemControl(AnalogAction action, double... inputs)
    {
        if (aligning)
        {
            boolean moved = false;

            for (double input: inputs) moved |= input != 0.0;
            if (!moved)
            {
                sticksReleased = true;
            }
            else if (sticksReleased)
            {
                cancelClimbAlign();
            }
        }
        super.subsystemControl(action, inputs);
    }   //subsystemControl

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        super.cancel();
        if (robotBase != null)
        {
            robotBase.cancel();
        }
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
        // DriveBase does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // DriveBase does not support resetState.
    }   //resetState

    /**
     * This method is called to publish the NetworkTable entries for the subsystem to the Dashboard at Subsystem
     * construction time.
     */
    @Override
    public void publishToDashboard()
    {
        // The subsystem puts its status entries in updateStatus.
    }   //publishToDashboard

}   //class DriveBase
