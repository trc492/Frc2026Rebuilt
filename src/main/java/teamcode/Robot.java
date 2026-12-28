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
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,g
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.discrete.AnalogInput;
import org.wpilib.vision.camera.UsbCamera;
import org.wpilib.vision.stream.CameraServer;

import frclib.driverio.FrcDashboard;
import frclib.driverio.FrcXboxController;
import frclib.robotcore.FrcRobot;
import teamcode.autotasks.TaskAutoClimb;
import teamcode.autotasks.TaskAutoPickup;
import teamcode.autotasks.TaskAutoShoot;
import teamcode.indicators.LEDIndicator;
import teamcode.subsystems.Climber;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import teamcode.vision.Vision;
import teamcode.vision.VisionLocalizer;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcCANBus;
import trclib.robotcore.TrcField;
import trclib.robotcore.TrcRobot.RunMode;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVisionLocalizer;

/**
 * The Main class is configured to instantiate and automatically run this class,
 * and to call the functions corresponding to each mode, as described in the TrcRobot
 * documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main class to reflect the name change.
 */
public class Robot extends FrcRobot
{
    // Global objects.
    public static final String moduleName = Robot.class.getSimpleName();
    // Inputs.
    public FrcXboxController driverController;
    public FrcXboxController operatorController;
    // Sensors.
    public AnalogInput pressureSensor;
    // Robot Drive.
    public DriveBase robotDriveBase;
    // Miscellaneous hardware.
    public LEDIndicator ledIndicator;
    // Vision.
    public Vision vision;
    public VisionLocalizer visionLocalizer;
    // Hybrid mode objects.
    public Command m_autonomousCommand;
    // Other subsystems.
    public Shooter shooterSubsystem;
    public TrcShooter leftShooter;
    public TrcShooter rightShooter;
    public TrcRollerIntake leftTransfer;
    public TrcRollerIntake rightTransfer;
    public TrcMotor turret;
    public TrcMotor feeder;
    public Intake intakeSubsystem;
    public TrcMotor intake;
    public Climber climberSubsystem;
    public TrcMotor climber;
    // Auto Tasks.
    public TaskAutoShoot autoShootTask;
    public TaskAutoPickup autoPickupTask;
    public TaskAutoClimb autoClimbTask;

    /**
     * Constructor: Creates an instance of the object. It creates and initializes all robot hardware and subsystems.
     *
     * To create a new subsystem, follow the steps below:
     * 1. Create the new subsystem class.
     * 2. Add a switch in RobotParams.Preferences to enable/disable the subsystem.
     * 3. Create a public class variable for the new subsystem.
     * 4. Instantiate and initialize the new subsystem object in the constructor under the "Create other subsystems"
     *    section.
     * 5. Put code in FrcTeleOp to operate the subsystem if necessary (i.e. slowPeriodic/xxxButtonEvent).
     */
    @SuppressWarnings("unused")
    public Robot()
    {
        super(
            RobotParams.Preferences.robotType.toString(),
            new FrcRobot.Params()
                .setMirroredField(RobotParams.Game.mirroredField)
                // This robot's field frame starts at the blue alliance wall (see below).
                .setPoseAlliance(Alliance.BLUE)
                .setLogsEnabled(RobotParams.Preferences.useTraceLog, RobotParams.Preferences.useDataLog)
                .setZeroCalOnStart(
                    () -> FrcDashboard.getInstance().getBoolean(
                        Dashboard.DBKEY_PREFERENCE_SUBSYSTEM_ZEROCAL, RobotParams.Preferences.zeroCalSubsystems)));
        // Must be done before creating any CAN device.
        TrcCANBus.setDefaultBusName(RobotParams.HwConfig.CANBUS_DEFAULT);
        // The field of this robot's game. All field poses of this robot, including the AprilTag map of its vision
        // coprocessors, are measured from the right corner of the blue alliance wall. Must be done before using any
        // field pose.
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
        TrcField.getField().setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);

        // Publish the dashboard keys.
        new Dashboard();
        setTeamFolder(
            RobotParams.Robot.VOL_PATH, RobotParams.Robot.DEF_VOL_PATH, RobotParams.Robot.TEAM_FOLDER_NAME);
        // Create and initialize inputs.
        if (RobotParams.Preferences.hasDriverGameController)
        {
            driverController = new FrcXboxController(
                "DriverController", RobotParams.HwConfig.XBOX_DRIVER_CONTROLLER);
            // Read the drive controls in the robot frame: stick up and left positive, left trigger turns left.
            driverController.setLeftStickInverted(true, true);
            driverController.setRightStickInverted(true, true);
            driverController.setTriggerInverted(true);
        }

        if (RobotParams.Preferences.hasOperatorGameController)
        {
            operatorController = new FrcXboxController(
                "OperatorController", RobotParams.HwConfig.XBOX_OPERATOR_CONTROLLER);
            operatorController.setLeftStickInverted(false, true);
            operatorController.setRightStickInverted(false, true);
        }

        // Create and initialize sensors.
        if (RobotParams.Preferences.usePressureSensor)
        {
            pressureSensor = new AnalogInput(RobotParams.HwConfig.AIN_PRESSURE_SENSOR);
        }

        // Create and initialize RobotInfo. This must be done early because subsequent components may require it.
        robotDriveBase = new DriveBase();
        setRobotBase(robotDriveBase.getRobotInfo(), robotDriveBase.getRobotBase());

        // Create and initialize sensors and indicators.
        ledIndicator =
            RobotParams.Preferences.useLED && robotInfo.ledInfos != null? new LEDIndicator(robotInfo.ledInfos): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null)
        {
            vision = new Vision(this);

            if (RobotParams.Preferences.visionLocalizationEnabled && robotBase != null)
            {
                visionLocalizer = new VisionLocalizer(this);
            }

            if (RobotParams.Preferences.useStreamCamera)
            {
                UsbCamera camera = CameraServer.startAutomaticCapture("DriverDisplay", 0);
                camera.setResolution(160, 120);
                camera.setFPS(10);
            }
        }

        //
        // Create and initialize other subsystems.
        //

        // If robotType is VisionOnly, the robot controller is disconnected from the robot for testing vision.
        // In this case, we should not instantiate any robot hardware.
        if (RobotParams.Preferences.robotType != DriveBase.RobotType.VisionOnly)
        {
            if (RobotParams.Preferences.useSubsystems)
            {
                // Create subsystems.
                if (RobotParams.Preferences.useLeftShooter || RobotParams.Preferences.useRightShooter)
                {
                    shooterSubsystem = new Shooter(this);
                    leftShooter = shooterSubsystem.getLeftShooter();
                    rightShooter = shooterSubsystem.getRightShooter();
                    leftTransfer = shooterSubsystem.getLeftTransfer();
                    rightTransfer = shooterSubsystem.getRightTransfer();
                    turret = shooterSubsystem.getTurret();
                    feeder = shooterSubsystem.getFeeder();
                }

                if (RobotParams.Preferences.useIntake)
                {
                    intakeSubsystem = new Intake(this);
                    intake = intakeSubsystem.getIntake();
                }

                if (RobotParams.Preferences.useClimber)
                {
                    climberSubsystem = new Climber();
                    climber = climberSubsystem.getClimber();
                }

                TrcSubsystem.loadTuneParams(RobotParams.Preferences.testSubsystemName);

                // Create autotasks.
                autoShootTask = RobotParams.Preferences.useAutoShootTask && shooterSubsystem != null?
                    new TaskAutoShoot(this): null;
                autoPickupTask = RobotParams.Preferences.useAutoPickupTask && intakeSubsystem != null?
                    new TaskAutoPickup(this): null;
                autoClimbTask = RobotParams.Preferences.useAutoClimbTask && climberSubsystem != null?
                    new TaskAutoClimb(this): null;
            }
        }

        //
        // Miscellaneous initializations.
        //
        // Enable LostComm detection.
        if (dashboard.getBoolean(
                Dashboard.DBKEY_PREFERENCE_COMMSTATUS_MONITOR, RobotParams.Preferences.useCommStatusMonitor))
        {
            enableCommLossStop();
        }
        //
        // Create Robot Modes. This must be the last step.
        //
        setupRobotModes(new FrcTeleOp(this), new FrcAuto(this), new FrcTest(this), new FrcDisabled(this));
    }   //Robot

    /**
     * This method is called by robotStartMode for the season's start work.
     *
     * @param runMode specifies the robot mode that is about to start.
     * @param prevMode specifies the previous robot mode.
     */
    @Override
    protected void onStartMode(RunMode runMode, RunMode prevMode)
    {
        if (runMode != RunMode.DISABLED_MODE)
        {
            if (FrcAuto.autoChoices.strategy == null)
            {
                // The auto choices were not submitted since the robot code started, use what the dashboard shows.
                globalTracer.traceWarn(moduleName, "Auto choices were not submitted, using the dashboard choices.");
                FrcAuto.autoChoices.fetchChoices();
            }

            if (robotBase != null && runMode != RunMode.AUTO_MODE && RobotParams.Preferences.useGyroAssist)
            {
                robotBase.driveBase.setGyroAssistEnabled(robotBase.pidDrive.getTurnPidCtrl());
            }

            if (ledIndicator != null)
            {
                ledIndicator.reset();
            }

            if (visionLocalizer != null)
            {
                // Auto paths change the mode at their waypoints, so set it again for every robot mode.
                visionLocalizer.setLocalizationMode(TrcVisionLocalizer.LocalizationMode.Fused, false, false);
            }
        }
    }   //onStartMode

    /**
     * This method is called by robotStopMode for the season's stop work.
     *
     * @param runMode specifies the robot mode that has stopped.
     * @param nextMode specifies the next robot mode.
     */
    @Override
    protected void onStopMode(RunMode runMode, RunMode nextMode)
    {
        if (ledIndicator != null)
        {
            ledIndicator.reset();
        }
    }   //onStopMode

    /**
     * This method is called periodically in the specified run mode. This is typically used to execute periodic tasks
     * that's common to all run modes.
     *
     * @param runMode specifies the current run mode.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void robotModePeriodic(RunMode runMode, boolean slowPeriodicLoop)
    {
        if (shooterSubsystem != null)
        {
            // Vision needs to know where the turret was when a camera frame was taken.
            shooterSubsystem.recordTurretPosition();
        }

        Runtime runtime = Runtime.getRuntime();
        long usedMemoryMB = (runtime.totalMemory() - runtime.freeMemory()) / (1024 * 1024);
        dashboard.putNumber("Memory/UsedMB", usedMemoryMB);

        if (slowPeriodicLoop)
        {
            Dashboard.checkDashboardUpdateEnabled();
            if (dashboard.getBoolean(Dashboard.DBKEY_AUTO_CHOICES_SUBMIT, false))
            {
                FrcAuto.autoChoices.fetchChoices();
dashboard.displayPrintf(7, "%s", FrcAuto.autoChoices);
                dashboard.putBoolean(Dashboard.DBKEY_AUTO_CHOICES_SUBMIT, false);
            }
        }

        if (RobotParams.Preferences.hybridMode)
        {
            // Runs the Command Based Scheduler. This is responsible for polling buttons, adding newly-scheduled
            // commands, running already-scheduled commands, removing finished or interrupted commands, and running
            // subsystem periodic() methods.  This must be called from the robot's periodic block in order for anything
            // in the Command-based framework to work.
            CommandScheduler.getInstance().run();
        }
    }   //robotModePeriodic

    /**
     * This method sets the robot's starting position according to the autonomous choices.
     *
     * @param autoChoices specifies the autoChoices object to select the robot starting position.
     */
    public void setRobotStartPosition(FrcAuto.AutoChoices autoChoices)
    {
        int startPosIndex = FrcAuto.autoChoices.startPos.value;
        TrcPose2d robotPose = adjustPoseByAlliance(
            FrcAuto.autoChoices.alliance, RobotParams.Game.blueStartPoses[startPosIndex]);
        robotBase.driveBase.setFieldPosition(robotPose);
    }   //setRobotStartPosition

    /**
     * This method sets the drive orientation mode and update the LEDs if necessary.
     *
     * @param orientation specifies the drive orientation.
     * @param resetHeading specifies true to also reset the robot heading, only valid for FIELD mode.
     */
    public void setDriveOrientation(DriveOrientation orientation, boolean resetHeading)
    {
        if (robotBase != null)
        {
            robotDriveBase.setDriveOrientation(orientation, resetHeading);
            if (ledIndicator != null)
            {
                ledIndicator.setDriveOrientation(orientation);
            }
        }
    }   //setDriveOrientation

    /**
     * This method returns the relative pose from the center point of the two shooters to the target.
     *
     * @return relative pose from center point of the two shooters to the target.
     */
    public TrcPose2d getShooterToTargetPose()
    {
        TrcPose2d targetPose = null;
        TrcPose2d goalFieldPose = shooterSubsystem.getGoalFieldPose();

        if (goalFieldPose != null)
        {
            TrcPose2d robotFieldPose = robotBase.driveBase.getFieldPosition();
            // The shooters' center point is 6 inches behind robot center.
            TrcPose2d shooterFieldPose = robotFieldPose.addRelativePose(new TrcPose2d(-6.0, 0.0, 0.0));

            targetPose = goalFieldPose.relativeTo(shooterFieldPose);
            // targetPose angle should be the robot's bearing to target (counter-clockwise positive).
            targetPose.angle = Math.toDegrees(Math.atan2(targetPose.y, targetPose.x));
            globalTracer.traceDebug(
                moduleName, "robotPose=%s, shooterPose=%s, goalPose=%s, targetPose=%s",
                robotFieldPose, shooterFieldPose, goalFieldPose, targetPose);
        }

        return targetPose;
    }   //getShooterToTargetPose

    //
    // Getters for sensor data.
    //

    /**
     * This method returns the pressure value from the pressure sensor.
     *
     * @return pressure value.
     */
    public double getPressure()
    {
        return pressureSensor != null? (pressureSensor.getVoltage() - 0.5) * 50.0: 0.0;
    }   //getPressure

}   //class Robot
