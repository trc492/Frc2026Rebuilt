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

import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;

import teamcode.subsystems.Climber;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import teamcode.vision.Vision;
import trclib.robotcore.TrcField;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimRobotModel;
import trclib.simulation.TrcSimRobotModel.Part;
import trclib.simulation.TrcSimulator;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVision;

/**
 * This class describes the mechanisms of this robot for simulation: what each motor moves, its inertia, friction and
 * hard stops. It also simulates the shooter cameras with PhotonVision's own simulation. It is not used on the real
 * robot. The drive base is described by its robot info. The motors that are not listed here (e.g. intake and transfers)
 * spin freely.
 * <p>
 * It also describes the moving parts of the "Rebuilt 2026" robot model, for the 3D view of AdvantageScope.
 */
public final class Simulation
{
    // Estimated from the size and weight of the mechanisms, not measured. Inertia is in kg*m^2.
    private static final double FLYWHEEL_INERTIA    = 0.002;
    private static final double TILT_INERTIA        = 0.05;
    private static final double TURRET_INERTIA      = 0.3;
    private static final double FEEDER_INERTIA      = 0.0001;
    private static final double CLIMBER_MASS        = 5.0;      // in kg
    private static final double TILT_FRICTION       = 0.3;      // in volts
    private static final double TURRET_FRICTION     = 0.3;      // in volts
    private static final double CLIMBER_FRICTION    = 0.2;      // in volts
    // Where the mechanisms are when the robot is turned on.
    private static final double TILT_START_ANGLE    = 22.0;     // in degrees
    private static final double TURRET_START_ANGLE  = 0.0;      // in degrees
    // Hard stops, a little outside of the software limits.
    private static final double TILT_UPPER_STOP     = 48.0;     // in degrees
    private static final double TURRET_LOWER_STOP   = -181.0;   // in degrees
    private static final double TURRET_UPPER_STOP   = 173.0;    // in degrees

    // For the robot model.
    private static final double HOPPER_TRAVEL       = 11.0;     // in inches
    // The turrets are drawn facing 36 degrees to the right, so the drawn hoods tilt about this axis.
    private static final double TURRET_CAD_ANGLE    = -36.14;   // in degrees
    private static final Translation3d hoodAxis     = new Translation3d(0.5898, 0.8076, 0.0);
    // The tilt at which the hoods are drawn, measured from the model.
    private static final double HOOD_CAD_ANGLE      = 51.4;     // in degrees
    // Assumed: spindexer turns per feeder motor turn, and the time the intake takes to drop at its normal power.
    private static final double SPINDEXER_RATIO     = 0.1;
    private static final double DEPLOY_TIME         = 0.5;      // in seconds

    // Assumed, not measured: lens, frame rate, delay, how exactly the corners of an AprilTag are found, and how small it
    // can be in the picture. To measure the last one, move away from a tag until the camera loses it.
    private static final double CAMERA_DIAGONAL_FOV = 80.0;     // in degrees
    private static final double CAMERA_FPS          = 30.0;
    private static final double CAMERA_LATENCY      = 35.0;     // in msec
    private static final double CAMERA_PIXEL_ERROR  = 0.1;      // in pixels, average
    private static final double CAMERA_PIXEL_STDDEV = 0.05;     // in pixels
    private static final double CAMERA_MIN_TAG_SIZE = 18.0;     // in pixels, side of a square with the same area

    private static boolean camerasEnabled           = true;
    private static VisionSystemSim visionSim        = null;
    private static PhotonCameraSim leftCameraSim    = null;
    private static PhotonCameraSim rightCameraSim   = null;
    private static double intakeAngle               = Intake.Params.DEPLOYER_RETRACT_POS;
    private static double prevTime                  = 0.0;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private Simulation()
    {
    }   //Simulation

    /**
     * This method adds the mechanisms of all subsystems to the simulation. It must be called before the subsystems
     * create their motors.
     */
    public static void addMechanisms()
    {
        DCMotor kraken = DCMotor.getKrakenX60Foc(1);
        DCMotor neo = DCMotor.getNeo(1);

        // Shooters. The second motor of each flywheel follows the first one.
        addFlywheel(Shooter.Params.LSHOOTER_PRIMARY_MOTOR_NAME, kraken, Shooter.Params.LSHOOTER_MOTOR_FF_KS);
        addFlywheel(Shooter.Params.RSHOOTER_PRIMARY_MOTOR_NAME, kraken, Shooter.Params.RSHOOTER_MOTOR_FF_KS);
        addTilt(Shooter.Params.LTILT_MOTOR_NAME, neo);
        addTilt(Shooter.Params.RTILT_MOTOR_NAME, neo);
        TrcSimulator.addMechanism(
            Shooter.Params.FEEDER_MOTOR_NAME, TrcSimMechanism.createFlywheel(neo, 1.0, FEEDER_INERTIA));

        // Rotations of the turret encoder in use per rotation of the turret. It is 1.0 for the absolute encoder on the
        // turret, the gears are then between the motor and the encoder.
        double turretEncRatio = 360.0/Shooter.Params.TURRET_ENC_DEG_PER_ROTATION;
        TrcSimulator.addMechanism(
            Shooter.Params.TURRET_MOTOR_NAME,
            TrcSimMechanism.createRotary(
                neo.withReduction(360.0/Shooter.Params.TURRET_MOTOR_DEG_PER_COUNT/turretEncRatio), turretEncRatio,
                TURRET_INERTIA, TURRET_LOWER_STOP, TURRET_UPPER_STOP)
            .setFriction(TURRET_FRICTION).setState(TURRET_START_ANGLE, 0.0));

        // Climber.
        TrcSimulator.addMechanism(
            Climber.Params.CLIMBER_MOTOR_NAME,
            TrcSimMechanism.createElevator(
                neo, Climber.Params.CLIMBER_GEAR_RATIO, CLIMBER_MASS,
                Climber.Params.CLIMBER_INCHES_PER_COUNT*Climber.Params.CLIMBER_GEAR_RATIO/(2.0*Math.PI),
                Climber.Params.CLIMBER_MIN_POS, Climber.Params.CLIMBER_MAX_POS)
            .setFriction(CLIMBER_FRICTION));
    }   //addMechanisms

    /**
     * This method adds a shooter flywheel.
     *
     * @param motorName specifies the name of the motor.
     * @param motor specifies the data of the motor.
     * @param friction specifies the motor voltage it takes to overcome friction in volts.
     */
    private static void addFlywheel(String motorName, DCMotor motor, double friction)
    {
        TrcSimulator.addMechanism(
            motorName,
            TrcSimMechanism.createFlywheel(motor, Shooter.Params.SHOOTER_MOTOR_GEAR_RATIO, FLYWHEEL_INERTIA)
            .setFriction(friction));
    }   //addFlywheel

    /**
     * This method adds the tilt of a shooter.
     *
     * @param motorName specifies the name of the motor.
     * @param motor specifies the data of the motor.
     */
    private static void addTilt(String motorName, DCMotor motor)
    {
        TrcSimulator.addMechanism(
            motorName,
            TrcSimMechanism.createRotary(
                motor, Shooter.Params.TILT_MOTOR_GEAR_RATIO, TILT_INERTIA, Shooter.Params.TILT_POS_OFFSET,
                TILT_UPPER_STOP)
            .setFriction(TILT_FRICTION).setState(TILT_START_ANGLE, 0.0));
    }   //addTilt

    /**
     * This method describes the moving parts of the "Rebuilt 2026" robot model of AdvantageScope. The order of the
     * parts and their pivots are the ones of the components in its config.json.
     *
     * @param robot specifies the robot object. Its subsystems don't need to exist yet.
     */
    public static void addRobotModel(Robot robot)
    {
        // One motor turns both turrets.
        Part leftTurret = new Part(-0.15245, 0.1873, 0.4246)
            .setRotation(TrcSimRobotModel.UP, Shooter.Params.TURRET_MOTOR_NAME, 1.0, -TURRET_CAD_ANGLE);
        Part rightTurret = new Part(-0.15245, -0.1873, 0.4246)
            .setRotation(TrcSimRobotModel.UP, Shooter.Params.TURRET_MOTOR_NAME, 1.0, -TURRET_CAD_ANGLE);
        String[] steerMotors = DriveBase.RebuiltRobotInfo.STEER_MOTOR_NAMES;

        TrcSimulator.setRobotModel(
            new TrcSimRobotModel()
            // Intake.
            .addPart(
                new Part(0.24129, 0.162587, 0.206344)
                .setRotation(TrcSimRobotModel.LEFT, () -> -getIntakeAngle(robot)))
            // Hopper. It slides back from its drawn, extended position when the intake is folded up.
            .addPart(
                new Part(0.009515, -0.346084, 0.523844)
                .setSlide(
                    TrcSimRobotModel.FORWARD,
                    () -> -HOPPER_TRAVEL*getIntakeAngle(robot)/Intake.Params.DEPLOYER_RETRACT_POS))
            // Turrets, each followed by the tilt that rides on it.
            .addPart(leftTurret)
            .addPart(
                new Part(-0.07275, 0.1291, 0.467).setCarrier(leftTurret)
                .setRotation(hoodAxis, Shooter.Params.LTILT_MOTOR_NAME, 1.0, -HOOD_CAD_ANGLE))
            .addPart(rightTurret)
            .addPart(
                new Part(-0.07275, -0.2455, 0.467).setCarrier(rightTurret)
                .setRotation(hoodAxis, Shooter.Params.RTILT_MOTOR_NAME, 1.0, -HOOD_CAD_ANGLE))
            // Climber.
            .addPart(
                new Part(-0.303019, -6e-05, 0.340329)
                .setSlide(
                    TrcSimRobotModel.UP, Climber.Params.CLIMBER_MOTOR_NAME, 1.0, -Climber.Params.CLIMBER_MIN_POS))
            // Left and right spindexers. Assumed: they spin in opposite directions.
            .addPart(
                new Part(0.071417, 0.114291, 0.163481)
                .setRotation(TrcSimRobotModel.UP, Shooter.Params.FEEDER_MOTOR_NAME, SPINDEXER_RATIO, 0.0))
            .addPart(
                new Part(0.071417, -0.114283, 0.163481)
                .setRotation(TrcSimRobotModel.UP, Shooter.Params.FEEDER_MOTOR_NAME, -SPINDEXER_RATIO, 0.0))
            // Swerve modules: front left, front right, back left, back right.
            .addPart(
                new Part(0.28255, 0.2826, 0.0507).setRotation(TrcSimRobotModel.UP, steerMotors[0], 1.0, 0.0))
            .addPart(
                new Part(0.28255, -0.2826, 0.0507).setRotation(TrcSimRobotModel.UP, steerMotors[1], 1.0, 0.0))
            .addPart(
                new Part(-0.28255, 0.2826, 0.0507).setRotation(TrcSimRobotModel.UP, steerMotors[2], 1.0, 0.0))
            .addPart(
                new Part(-0.28255, -0.2826, 0.0507).setRotation(TrcSimRobotModel.UP, steerMotors[3], 1.0, 0.0)));
    }   //addRobotModel

    /**
     * This method turns the simulated cameras off for a program that tests driving alone: it may tell the robot a wrong
     * position on purpose, which vision would correct. Call it before creating the robot.
     */
    public static void disableCameras()
    {
        camerasEnabled = false;
        // PhotonLib would report the missing cameras again and again.
        PhotonCamera.setVersionCheckEnabled(false);
    }   //disableCameras

    /**
     * This method adds the shooter cameras to the simulation. They see the AprilTags of the field, but no fuel, and
     * nothing blocks their view.
     *
     * @param vision specifies the vision subsystem that reads the cameras.
     */
    public static void addCameras(Vision vision)
    {
        if (camerasEnabled)
        {
            visionSim = new VisionSystemSim("Shooter");
            visionSim.addAprilTags(TrcField.getField());
            leftCameraSim = addCamera(vision.leftShooterVision, Vision.leftShooterCamInfo);
            rightCameraSim = addCamera(vision.rightShooterVision, Vision.rightShooterCamInfo);
        }
    }   //addCameras

    /**
     * This method adds a shooter camera to the simulation.
     *
     * @param camera specifies the camera, null if it is not used.
     * @param camInfo specifies the camera info.
     * @return simulated camera, null if it is not used.
     */
    private static PhotonCameraSim addCamera(PhotonCamera camera, TrcVision.CameraInfo camInfo)
    {
        PhotonCameraSim cameraSim = null;

        if (camera != null)
        {
            SimCameraProperties properties = new SimCameraProperties();
            properties.setCalibration(
                camInfo.camImageWidth, camInfo.camImageHeight, Rotation2d.fromDegrees(CAMERA_DIAGONAL_FOV));
            properties.setCalibError(CAMERA_PIXEL_ERROR, CAMERA_PIXEL_STDDEV);
            properties.setFPS(CAMERA_FPS);
            properties.setAvgLatencyMs(CAMERA_LATENCY);
            // The same noise in every run, so that runs can be compared.
            properties.setRandomSeed(0);
            // The coprocessor uses the same AprilTag map as the robot.
            cameraSim = new PhotonCameraSim(camera, properties, TrcField.getField());
            cameraSim.setMinTargetAreaPixels(CAMERA_MIN_TAG_SIZE*CAMERA_MIN_TAG_SIZE);
            // Drawing the pictures takes time in the main loop.
            cameraSim.enableRawStream(false);
            cameraSim.enableProcessedStream(false);
            visionSim.addCamera(cameraSim, Vision.getRobotToShooterCamera(camInfo, TURRET_START_ANGLE));
        }

        return cameraSim;
    }   //addCamera

    /**
     * This method moves the simulated cameras with the robot and its turret, and lets them take their pictures. It must
     * be called in every loop of the simulation.
     */
    public static void updateCameras()
    {
        if (visionSim != null && TrcSimulator.getDriveBase() != null)
        {
            // Where the turret really is, not where the robot code thinks it is.
            double turretAngle = TrcSimulator.getMechanism(Shooter.Params.TURRET_MOTOR_NAME).getPosition();

            if (leftCameraSim != null)
            {
                visionSim.adjustCamera(
                    leftCameraSim, Vision.getRobotToShooterCamera(Vision.leftShooterCamInfo, turretAngle));
            }

            if (rightCameraSim != null)
            {
                visionSim.adjustCamera(
                    rightCameraSim, Vision.getRobotToShooterCamera(Vision.rightShooterCamInfo, turretAngle));
            }
            visionSim.update(TrcSimulator.getDriveBase().getPose().toPose2d());
        }
    }   //updateCameras

    /**
     * This method calculates the angle of the intake. It has no motor or encoder that lowers it: spinning it inward
     * drops the intake and the hopper. Nothing in the robot code brings them back up.
     *
     * @param robot specifies the robot object.
     * @return angle in degrees.
     */
    private static double getIntakeAngle(Robot robot)
    {
        double currTime = TrcTimer.getCurrentTime();
        double dropRate = Intake.Params.DEPLOYER_RETRACT_POS/DEPLOY_TIME/Intake.Params.INTAKE_POWER;
        double intakePower = robot.intake != null? Math.max(robot.intake.getPower(), 0.0): 0.0;

        intakeAngle = Math.max(
            Intake.Params.DEPLOYER_EXTEND_POS, intakeAngle - intakePower*dropRate*(currTime - prevTime));
        prevTime = currTime;
        return intakeAngle;
    }   //getIntakeAngle

}   //class Simulation
