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

import org.wpilib.math.system.DCMotor;

import teamcode.subsystems.Climber;
import teamcode.subsystems.Shooter;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimulator;

/**
 * This class describes the mechanisms of this robot for simulation: what each motor moves, its inertia, friction and
 * hard stops. It is not used on the real robot. The drive base is described by its robot info. The motors that are not
 * listed here (e.g. intake, feeder and transfers) spin freely.
 */
public final class Simulation
{
    // Estimated from the size and weight of the mechanisms, not measured. Inertia is in kg*m^2.
    private static final double FLYWHEEL_INERTIA    = 0.002;
    private static final double TILT_INERTIA        = 0.05;
    private static final double TURRET_INERTIA      = 0.3;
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

}   //class Simulation
