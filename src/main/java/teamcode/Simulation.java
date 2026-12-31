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

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;

import frclib.drivebase.FrcSwerveBase;
import teamcode.subsystems.Climber;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import trclib.motor.TrcMotor;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimulator;
import trclib.timer.TrcTimer;

/**
 * This class describes the mechanisms of this robot for simulation: what each motor moves, its inertia, friction and
 * hard stops. It is not used on the real robot. The drive base is described by its robot info. The motors that are not
 * listed here (e.g. intake and transfers) spin freely.
 * <p>
 * It also publishes where the parts of the robot are, for the "Rebuilt 2026" robot model of AdvantageScope.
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

    private static final String COMPONENTS_TOPIC     = "/Sim/Components";
    // Pivots of the parts in the order of the components in the config.json of the robot model. They are its
    // zeroedPosition values, negated: in meters from the center of the robot on the floor.
    private static final Translation3d[] PIVOTS =
    {
        new Translation3d(0.24129, 0.162587, 0.206344),     // 0: intake
        new Translation3d(0.009515, -0.346084, 0.523844),   // 1: hopper
        new Translation3d(-0.15245, 0.1873, 0.4246),        // 2: left turret
        new Translation3d(-0.07275, 0.1291, 0.467),         // 3: left tilt, rides on the left turret
        new Translation3d(-0.15245, -0.1873, 0.4246),       // 4: right turret
        new Translation3d(-0.07275, -0.2455, 0.467),        // 5: right tilt, rides on the right turret
        new Translation3d(-0.303019, -6e-05, 0.340329),     // 6: climber
        new Translation3d(0.071417, 0.114291, 0.163481),    // 7: left spindexer
        new Translation3d(0.071417, -0.114283, 0.163481),   // 8: right spindexer
        new Translation3d(0.28255, 0.2826, 0.0507),         // 9: front left swerve module
        new Translation3d(0.28255, -0.2826, 0.0507),        // 10: front right swerve module
        new Translation3d(-0.28255, 0.2826, 0.0507),        // 11: back left swerve module
        new Translation3d(-0.28255, -0.2826, 0.0507)        // 12: back right swerve module
    };
    private static final int FIRST_MODULE           = 9;
    private static final Translation3d UP           = new Translation3d(0.0, 0.0, 1.0);
    private static final Translation3d RIGHT        = new Translation3d(0.0, -1.0, 0.0);
    // How far the hopper slides back from its drawn, extended position when the intake is folded up.
    private static final double HOPPER_TRAVEL       = 0.2794;   // in meters
    // The turrets are drawn facing 36 degrees to the right, so the drawn hoods tilt about this axis.
    private static final double TURRET_CAD_ANGLE    = -36.14;   // in degrees
    private static final Translation3d HOOD_AXIS    = new Translation3d(0.5898, 0.8076, 0.0);
    // The tilt at which the hoods are drawn, measured from the model.
    private static final double HOOD_CAD_ANGLE      = 51.4;     // in degrees
    // Assumed: spindexer turns per feeder motor turn, and the time the intake takes to drop at its normal power.
    private static final double SPINDEXER_RATIO     = 0.1;
    private static final double DEPLOY_TIME         = 0.5;      // in seconds
    private static final double INCHES_TO_METERS    = 0.0254;

    private static StructArrayPublisher<Pose3d> componentsPublisher = null;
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
     * This method publishes the poses of the moving parts relative to the robot. It must be called periodically.
     *
     * @param robot specifies the robot object, with all subsystems created.
     */
    public static void publishComponents(Robot robot)
    {
        if (componentsPublisher == null)
        {
            componentsPublisher = NetworkTableInstance.getDefault()
                .getStructArrayTopic(COMPONENTS_TOPIC, Pose3d.struct).publish();
        }

        // The intake has no motor or encoder that lowers it: spinning it inward drops the intake and the hopper.
        // Nothing in the robot code brings them back up.
        double currTime = TrcTimer.getCurrentTime();
        double dropRate = Intake.Params.DEPLOYER_RETRACT_POS/DEPLOY_TIME/Intake.Params.INTAKE_POWER;
        double intakePower = robot.intake != null? Math.max(robot.intake.getPower(), 0.0): 0.0;
        intakeAngle = Math.max(
            Intake.Params.DEPLOYER_EXTEND_POS, intakeAngle - intakePower*dropRate*(currTime - prevTime));
        prevTime = currTime;

        // One motor turns both turrets.
        Rotation3d turretTurn = rotate(UP, getPosition(robot.turret) - TURRET_CAD_ANGLE);
        double climberHeight = getPosition(robot.climber) - Climber.Params.CLIMBER_MIN_POS;
        double spindexerAngle = getPosition(robot.feeder)*SPINDEXER_RATIO;
        Pose3d[] poses = new Pose3d[PIVOTS.length];
        poses[0] = new Pose3d(PIVOTS[0], rotate(RIGHT, intakeAngle));
        poses[1] = new Pose3d(
            PIVOTS[1].plus(new Translation3d(
                -HOPPER_TRAVEL*intakeAngle/Intake.Params.DEPLOYER_RETRACT_POS, 0.0, 0.0)), new Rotation3d());
        poses[2] = new Pose3d(PIVOTS[2], turretTurn);
        poses[3] = getTiltPose(
            turretTurn, 2, 3, getPosition(robot.leftShooter != null? robot.leftShooter.getTiltMotor(): null));
        poses[4] = new Pose3d(PIVOTS[4], turretTurn);
        poses[5] = getTiltPose(
            turretTurn, 4, 5, getPosition(robot.rightShooter != null? robot.rightShooter.getTiltMotor(): null));
        poses[6] = new Pose3d(
            PIVOTS[6].plus(new Translation3d(0.0, 0.0, climberHeight*INCHES_TO_METERS)), new Rotation3d());
        // Assumed: the spindexers spin in opposite directions.
        poses[7] = new Pose3d(PIVOTS[7], rotate(UP, spindexerAngle));
        poses[8] = new Pose3d(PIVOTS[8], rotate(UP, -spindexerAngle));
        TrcMotor[] steerMotors =
            robot.robotBase instanceof FrcSwerveBase? ((FrcSwerveBase) robot.robotBase).steerMotors: null;
        for (int i = FIRST_MODULE; i < poses.length; i++)
        {
            poses[i] = new Pose3d(
                PIVOTS[i], rotate(UP, getPosition(steerMotors != null? steerMotors[i - FIRST_MODULE]: null)));
        }
        componentsPublisher.set(poses);
    }   //publishComponents

    /**
     * This method returns the true position of the mechanism that a motor moves.
     *
     * @param motor specifies the motor, can be null if the robot doesn't have it.
     * @return position in degrees, or inches for the climber, 0.0 if there is no simulated motor.
     */
    private static double getPosition(TrcMotor motor)
    {
        TrcSimMechanism mechanism = motor != null? TrcSimulator.getMechanism(motor.toString()): null;
        return mechanism != null? mechanism.getPosition(): 0.0;
    }   //getPosition

    /**
     * This method creates a rotation about an axis.
     *
     * @param axis specifies the axis.
     * @param angle specifies the angle in degrees.
     * @return rotation.
     */
    private static Rotation3d rotate(Translation3d axis, double angle)
    {
        return new Rotation3d(axis.toVector(), Math.toRadians(angle));
    }   //rotate

    /**
     * This method calculates the pose of a tilt, which its turret carries around.
     *
     * @param turretTurn specifies the rotation of the turret from its drawn position.
     * @param turretIndex specifies the index of the turret in the robot model.
     * @param tiltIndex specifies the index of the tilt in the robot model.
     * @param tiltAngle specifies the tilt angle in degrees.
     * @return pose relative to the robot in meters.
     */
    private static Pose3d getTiltPose(Rotation3d turretTurn, int turretIndex, int tiltIndex, double tiltAngle)
    {
        Translation3d arm = PIVOTS[tiltIndex].minus(PIVOTS[turretIndex]);

        return new Pose3d(
            PIVOTS[turretIndex].plus(arm.rotateBy(turretTurn)),
            rotate(HOOD_AXIS, tiltAngle - HOOD_CAD_ANGLE).rotateBy(turretTurn));
    }   //getTiltPose

}   //class Simulation
