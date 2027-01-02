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
import frclib.robotcore.FrcRobot;
import pathinglib.DriverAlign;
import pathinglib.PathingMgr;
import pathinglib.TrajectoryDrive;
import pathinglib.TrajectoryTuner;
import teamcode.autotasks.TaskAutoClimb;
import teamcode.autotasks.TaskAutoPickup;
import teamcode.autotasks.TaskAutoShoot;
import teamcode.gamepadprofiles.ProfileSelector;
import teamcode.indicators.LEDIndicator;
import teamcode.indicators.RumbleIndicator;
import teamcode.subsystems.Climber;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import teamcode.vision.Vision;
import teamcode.vision.VisionLocalizer;
import trclib.driverio.TrcGamepad;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcCANBus;
import trclib.robotcore.TrcField;
import trclib.simulation.TrcSimDriveBase;
import trclib.simulation.TrcSimulator;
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
    // If the robot is pushed off its path. More tries could leave no time to shoot in autonomous.
    private static final int MAX_REJOINS = 2;
    private static final double REJOIN_EXTRA_TIME = 3.0;    // in seconds
    // Inputs.
    public TrcGamepad driverGamepad;
    public TrcGamepad operatorGamepad;
    // Sensors.
    public AnalogInput pressureSensor;
    // Robot Drive.
    public DriveBase robotDriveBase;
    // Null if it is off or there is no drive base.
    public TrajectoryDrive trajectoryDrive;
    public TrajectoryTuner trajectoryTuner;
    public PathingMgr pathingMgr;
    public DriverAlign driverAlign;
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
    // Selects the gamepad profiles, created by FrcTeleOp.
    public ProfileSelector profileSelector;
    // Null if rumble is off or there is no such gamepad.
    public RumbleIndicator driverRumble;
    public RumbleIndicator operatorRumble;

    /**
     * Constructor: Creates an instance of the object. It creates and initializes all robot hardware and subsystems.
     *
     * To create a new subsystem, follow the steps below:
     * 1. Create the new subsystem class.
     * 2. Add a switch in RobotParams.Preferences to enable/disable the subsystem.
     * 3. Create a public class variable for the new subsystem.
     * 4. Instantiate and initialize the new subsystem object in the constructor under the "Create other subsystems"
     *    section.
     * 5. Declare the button and analog actions of the subsystem (see TrcSubsystem) and register them with the buttons
     *    and sticks in gamepadprofiles/DefaultProfile.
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
            driverGamepad = new TrcGamepad(
                "DriverController", RobotParams.HwConfig.XBOX_DRIVER_CONTROLLER);
            // Read the controls in the robot frame: stick up and left positive, left trigger turns left.
            driverGamepad.setLeftStickInverted(true, true);
            driverGamepad.setRightStickInverted(true, true);
            driverGamepad.setTriggerInverted(true);
        }

        if (RobotParams.Preferences.hasOperatorGameController)
        {
            operatorGamepad = new TrcGamepad(
                "OperatorController", RobotParams.HwConfig.XBOX_OPERATOR_CONTROLLER);
            operatorGamepad.setLeftStickInverted(true, true);
            operatorGamepad.setRightStickInverted(true, true);
        }

        // Create and initialize sensors.
        if (RobotParams.Preferences.usePressureSensor)
        {
            pressureSensor = new AnalogInput(RobotParams.HwConfig.AIN_PRESSURE_SENSOR);
        }

        // Describe what the motors move. Must be done before creating any motor.
        if (TrcSimulator.isHardwareSimulated())
        {
            Simulation.addMechanisms();
            Simulation.addRobotModel(this);
        }

        // Create and initialize RobotInfo. This must be done early because subsequent components may require it.
        robotDriveBase = new DriveBase(this);
        setRobotBase(robotDriveBase.getRobotInfo(), robotDriveBase.getRobotBase());
        if (RobotParams.Preferences.useChoreoPaths && robotInfo instanceof DriveBase.RebuiltRobotInfo &&
            robotBase != null)
        {
            trajectoryDrive = new TrajectoryDrive(
                "trajectoryDrive", robotBase.driveBase, DriveBase.RebuiltRobotInfo.trajectoryDriveParams);
            trajectoryTuner = DriveBase.createTrajectoryTuner(
                "TrajectoryDrive", robotBase.driveBase, trajectoryDrive);
            pathingMgr = DriveBase.createPathingMgr(
                "pathingMgr", robotBase.driveBase, trajectoryDrive,
                DriveBase.createPathingParams(DriveBase.RebuiltRobotInfo.JOIN_ACCELERATION),
                RobotParams.Preferences.usePathfinding);
            if (RobotParams.Preferences.usePathfinding)
            {
                pathingMgr.setAutoRejoin(MAX_REJOINS, REJOIN_EXTRA_TIME, this::relocalizeAfterPush);
                driverAlign = new DriverAlign(robotBase.driveBase, pathingMgr);
            }
        }

        if (RobotParams.Preferences.usePathfinding && driverAlign == null)
        {
            globalTracer.traceWarn(moduleName, "Finding a way is off, it needs useChoreoPaths and a drive base.");
        }

        // Create and initialize sensors and indicators.
        ledIndicator =
            RobotParams.Preferences.useLED && robotInfo.ledInfos != null? new LEDIndicator(robotInfo.ledInfos): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null)
        {
            vision = new Vision(this);
            if (TrcSimulator.isHardwareSimulated() &&
                RobotParams.Preferences.robotType == DriveBase.RobotType.RebuiltRobot)
            {
                // The simulated cameras ride on the turret of this robot.
                Simulation.addCameras(vision);
            }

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
                    climberSubsystem = new Climber(this);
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
    @SuppressWarnings("unused")
    @Override
    protected void onStartMode(RunMode runMode, RunMode prevMode)
    {
        if (runMode != RunMode.DISABLED_MODE)
        {
            if (FrcAuto.autoChoices.strategy == null)
            {
                // The choices were not submitted since the robot code started, use what the dashboard shows.
                globalTracer.traceWarn(moduleName, "Choices were not submitted, using the dashboard choices.");
                fetchDashboardChoices();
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
     * This method is called in every loop of the simulation, never on the real robot.
     */
    @Override
    public void simulationPeriodic()
    {
        super.simulationPeriodic();
        Simulation.updateCameras();
    }   //simulationPeriodic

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
                fetchDashboardChoices();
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
     * This method is called by cancelAll to cancel the drive base, including the trajectory drive.
     */
    @Override
    protected void cancelDriveBase()
    {
        if (trajectoryDrive != null) trajectoryDrive.cancel(null);
        super.cancelDriveBase();
    }   //cancelDriveBase

    /**
     * This method lets the cameras correct the position after the robot was pushed off its path. The wheels may have
     * slipped, so odometry may not know how far it was pushed.
     */
    private void relocalizeAfterPush()
    {
        if (visionLocalizer != null) visionLocalizer.setWaypointMode(0);
    }   //relocalizeAfterPush

    /**
     * This method reads the choices made on the dashboard. It is called when they are submitted, so time consuming work
     * that depends on them belongs here and not in the start of a robot mode.
     */
    private void fetchDashboardChoices()
    {
        FrcAuto.autoChoices.fetchChoices();
        ((FrcAuto) getAutoMode()).loadPath();
        profileSelector.fetchChoices();
    }   //fetchDashboardChoices

    /**
     * This method sets the robot's starting position according to the autonomous choices.
     *
     * @param autoChoices specifies the autoChoices object to select the robot starting position.
     */
    public void setRobotStartPosition(FrcAuto.AutoChoices autoChoices)
    {
        setRobotStartPosition(getRobotStartPosition(autoChoices));
    }   //setRobotStartPosition

    /**
     * This method returns the robot's starting position according to the autonomous choices.
     *
     * @param autoChoices specifies the autoChoices object to select the robot starting position.
     * @return field pose of the robot in inches and degrees.
     */
    public TrcPose2d getRobotStartPosition(FrcAuto.AutoChoices autoChoices)
    {
        return adjustPoseByAlliance(
            autoChoices.alliance, RobotParams.Game.blueStartPoses[autoChoices.startPos.value]);
    }   //getRobotStartPosition

    /**
     * This method sets the robot's starting position.
     *
     * @param robotPose specifies the field pose of the robot in inches and degrees.
     */
    public void setRobotStartPosition(TrcPose2d robotPose)
    {
        robotBase.driveBase.setFieldPosition(robotPose);

        TrcSimDriveBase simDriveBase = TrcSimulator.getDriveBase();
        if (simDriveBase != null)
        {
            // In simulation, nobody puts the robot at its start position.
            simDriveBase.setPose(robotPose);
        }
    }   //setRobotStartPosition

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
