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

package motorcheck;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;

import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.unmanaged.Unmanaged;
import com.revrobotics.sim.REVSim;
import com.revrobotics.sim.SparkMaxSim;

import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import frclib.motor.FrcCANSparkMax;
import frclib.motor.FrcCANTalonFX;
import frclib.motor.FrcSimSparkMax;
import trclib.motor.TrcMotor;
import trclib.simulation.TrcSimMechanism;
import trclib.simulation.TrcSimMotor;
import trclib.simulation.TrcSimulator;
import trclib.timer.TrcTimer;

/**
 * This class implements project 4 of PROJECTS.md: it does the same moves on our motor classes with the simulated
 * firmware of the vendor behind them, and on the simulated motors: TrcSimMotor for a TalonFX and FrcSimSparkMax, which
 * has the firmware of the vendor too, for a SPARK MAX. Both sides turn the same flywheel without friction and have
 * the same battery. Only the methods of TrcMotor are called for the moves.
 */
public class VendorMotorTest
{
    // How far velocity and position may be apart, as a part of their largest value in the move. Motors of the same type
    // differ by more than 5%, so a better match has no use. A wrong unit is a factor of at least 12.
    private static final double TOLERANCE           = 0.05;
    // A command to a TalonFX waits for the next CAN frame, and so does a reading. Nobody knows when that frame is, so
    // the same move is up to this much earlier or later every time.
    private static final int TALON_FRAME_PERIOD     = 10;       //in msec
    // The voltage jumps, so its average over some time is compared. This is 5% of the battery voltage.
    private static final double VOLTAGE_TOLERANCE   = 0.6;      //in volts
    private static final int VOLTAGE_PERIOD         = 50;       //in msec

    private static final double INERTIA             = 0.004;    //in kg*m^2
    private static final double BATTERY_VOLTAGE     = 12.0;     //in volts
    private static final double BATTERY_RESISTANCE  = 0.02;     //in ohms
    private static final double BATTERY_FILTER      = 0.05;
    private static final int START_TIME             = 1000;     //in msec
    private static final int TALON_CONFIG_TIME      = 300;      //in msec
    private static final int SPARK_CONFIG_TIME      = 100;      //in msec

    private static long nanoTime = 0;
    private static int nextCanId = 1;

    /**
     * This class records a move, one entry per msec.
     */
    private static class Recording
    {
        final double[] voltage, velocity, position;
        // What the robot code reads, in its own units.
        final double[] velocityReading, positionReading;

        Recording(int msec)
        {
            voltage = new double[msec];
            velocity = new double[msec];
            position = new double[msec];
            velocityReading = new double[msec];
            positionReading = new double[msec];
        }   //Recording

    }   //class Recording

    @BeforeAll
    public static void setUp() throws InterruptedException
    {
        assertTrue(HAL.initialize());
        TrcTimer.setPlatformTimeSource(() -> nanoTime);
        TrcSimMotor.setTimingVariation(null, 0.0);
        SimHooks.pauseTiming();
        // The simulated firmware of Phoenix 6 needs some time after its first motor was created.
        new FrcCANTalonFX("start", nextCanId++, "can_s0", null);
        long startTime = System.nanoTime();
        while (System.nanoTime() - startTime < START_TIME*1_000_000L)
        {
            enableRobot();
            Thread.sleep(20);
        }
    }   //setUp

    @AfterAll
    public static void tearDown()
    {
        TrcSimulator.shutdown();
        SimHooks.resumeTiming();
        DriverStationSim.resetData();
        DriverStationBackend.refreshData();
        TrcTimer.setPlatformTimeSource(null);
    }   //tearDown

    private static void enableRobot()
    {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        DriverStationBackend.refreshData();
        Unmanaged.feedEnable(100);
    }   //enableRobot

    private static DCMotor getMotorModel(boolean talonFx, int numMotors)
    {
        return talonFx? DCMotor.getKrakenX60(numMotors): DCMotor.getNeo(numMotors);
    }   //getMotorModel

    private static void configure(TrcMotor motor, Consumer<TrcMotor> config)
    {
        motor.resetFactoryDefault();
        motor.setBrakeModeEnabled(true);
        motor.setVoltageCompensationEnabled(BATTERY_VOLTAGE);
        config.accept(motor);
    }   //configure

    /**
     * This method does a move with our motor class and the simulated firmware of the vendor.
     *
     * @param talonFx specifies true for a TalonFX, false for a SPARK MAX.
     * @param msec specifies the time of each command in msec.
     * @param config specifies the method that configures the motor.
     * @param commands specifies the commands, one after the other.
     * @return recording of the move.
     */
    @SafeVarargs
    private static Recording runVendor(
        boolean talonFx, int msec, Consumer<TrcMotor> config, Consumer<TrcMotor>... commands)
    {
        Recording recording = new Recording(msec*commands.length);
        DCMotor model = getMotorModel(talonFx, 1);
        int canId = nextCanId++;
        TrcMotor motor;
        TalonFXSimState talonSim = null;
        SparkMaxSim sparkSim = null;

        if (talonFx)
        {
            FrcCANTalonFX talon = new FrcCANTalonFX("talon" + canId, canId, "can_s0", null);
            talonSim = talon.motor.getSimState();
            talonSim.setSupplyVoltage(BATTERY_VOLTAGE);
            motor = talon;
        }
        else
        {
            FrcCANSparkMax spark = new FrcCANSparkMax("spark" + canId, canId, "can_s0", true, null);
            sparkSim = new SparkMaxSim(spark.motor, model);
            sparkSim.enable();
            sparkSim.setBusVoltage(BATTERY_VOLTAGE);
            motor = spark;
        }
        configure(motor, config);
        // The voltage and the rotor of a TalonFX are in the direction of the motor itself, the values of a SPARK MAX
        // and of TrcSimMotor are in the direction of the robot code.
        double sign = talonFx && motor.isMotorInverted()? -1.0: 1.0;

        double batteryVoltage = BATTERY_VOLTAGE, velocity = 0.0, position = 0.0;
        int configTime = talonFx? TALON_CONFIG_TIME: SPARK_CONFIG_TIME;
        long startTime = System.nanoTime();
        for (int i = -configTime; i < recording.voltage.length; i++)
        {
            if (i % 20 == 0) enableRobot();
            if (i >= 0 && i % msec == 0)
            {
                // Java loads classes in the first call of a method, that time is not part of the move.
                long callTime = System.nanoTime();
                commands[i/msec].accept(motor);
                startTime += System.nanoTime() - callTime;
            }

            double voltage;
            if (talonFx)
            {
                // The simulated firmware of Phoenix 6 runs in real time.
                while (System.nanoTime() - startTime < (i + configTime + 1)*1_000_000L) Thread.onSpinWait();
                voltage = sign*talonSim.getMotorVoltage();
            }
            else
            {
                REVSim.step(Milliseconds.of(1));
                voltage = sparkSim.iterate(RotationsPerSecond.of(velocity)).in(Volts);
            }

            // Units of the motor model: radians, N*m and amperes.
            double current = (voltage - velocity*2.0*Math.PI/model.Kv)/model.R;
            double prevVelocity = velocity;
            velocity += model.Kt*current/INERTIA*0.001/(2.0*Math.PI);
            position += (prevVelocity + velocity)/2.0*0.001;
            double supplyCurrent = Math.max(current*voltage/batteryVoltage, 0.0);
            batteryVoltage += (BATTERY_VOLTAGE - supplyCurrent*BATTERY_RESISTANCE - batteryVoltage)*BATTERY_FILTER;

            if (talonFx)
            {
                talonSim.setSupplyVoltage(batteryVoltage);
                talonSim.setRawRotorPosition(sign*position);
                talonSim.setRotorVelocity(sign*velocity);
            }
            else
            {
                sparkSim.setBusVoltage(batteryVoltage);
            }
            // The first read of a signal starts its reports.
            double velocityReading = motor.getVelocity(), positionReading = motor.getPosition();

            if (i >= 0)
            {
                recording.voltage[i] = voltage;
                recording.velocity[i] = velocity;
                recording.position[i] = position;
                recording.velocityReading[i] = velocityReading;
                recording.positionReading[i] = positionReading;
            }
        }
        motor.setPower(0.0);

        return recording;
    }   //runVendor

    /**
     * This method does a move with the simulated motor that FrcMotorActuator creates.
     *
     * @param talonFx specifies true for a TalonFX, false for a SPARK MAX.
     * @param msec specifies the time of each command in msec.
     * @param config specifies the method that configures the motor.
     * @param commands specifies the commands, one after the other.
     * @return recording of the move.
     */
    @SafeVarargs
    private static Recording runOurs(
        boolean talonFx, int msec, Consumer<TrcMotor> config, Consumer<TrcMotor>... commands)
    {
        Recording recording = new Recording(msec*commands.length);
        TrcSimulator.shutdown();
        DCMotor model = getMotorModel(talonFx, 1);
        TrcSimMechanism mechanism = TrcSimMechanism.createFlywheel(model, 1.0, INERTIA).setFriction(0.0);
        TrcMotor motor;
        if (talonFx)
        {
            motor = new TrcSimMotor("sim" + nextCanId, mechanism);
        }
        else
        {
            int canId = nextCanId++;
            motor = new FrcSimSparkMax("sim" + canId, canId, "can_s0", true, mechanism, null);
        }
        configure(motor, config);

        for (int i = -TALON_CONFIG_TIME; i < recording.voltage.length; i++)
        {
            if (i >= 0 && i % msec == 0) commands[i/msec].accept(motor);
            if (!talonFx)
            {
                if (i % 20 == 0) enableRobot();
                REVSim.step(Milliseconds.of(1));
            }
            double prevVelocity = mechanism.getVelocity()/360.0;
            nanoTime += 1_000_000;
            TrcSimulator.update();
            double velocityReading = motor.getVelocity(), positionReading = motor.getPosition();
            if (i >= 0)
            {
                // The mechanism is in degrees.
                recording.velocity[i] = mechanism.getVelocity()/360.0;
                // A SPARK MAX only reports its voltage every 10 msec, so calculate it from the motion.
                double current =
                    (recording.velocity[i] - prevVelocity)*1000.0*2.0*Math.PI*INERTIA/model.Kt;
                recording.voltage[i] = current*model.R + recording.velocity[i]*2.0*Math.PI/model.Kv;
                recording.position[i] = mechanism.getPosition()/360.0;
                recording.velocityReading[i] = velocityReading;
                recording.positionReading[i] = positionReading;
            }
        }

        return recording;
    }   //runOurs

    /**
     * This method does the same move on both sides and compares them.
     *
     * @param name specifies the name of the move for the messages.
     * @param talonFx specifies true for a TalonFX, false for a SPARK MAX.
     * @param msec specifies the time of each command in msec.
     * @param config specifies the method that configures the motor.
     * @param commands specifies the commands, one after the other.
     * @return recording of the vendor side.
     */
    @SafeVarargs
    private static Recording compare(
        String name, boolean talonFx, int msec, Consumer<TrcMotor> config, Consumer<TrcMotor>... commands)
    {
        Recording vendor = runVendor(talonFx, msec, config, commands);
        Recording ours = runOurs(talonFx, msec, config, commands);
        int maxShift = talonFx? TALON_FRAME_PERIOD: 0;
        String[] differences =
        {
            check("velocity", vendor.velocity, ours.velocity, 1, maxShift, TOLERANCE*getMax(vendor.velocity)),
            check("position", vendor.position, ours.position, 1, maxShift, TOLERANCE*getMax(vendor.position)),
            check("voltage", vendor.voltage, ours.voltage, VOLTAGE_PERIOD, maxShift, VOLTAGE_TOLERANCE),
            // A reading waits for a frame after the command did.
            check("position reading", vendor.positionReading, ours.positionReading, 1, 2*maxShift,
                  TOLERANCE*getMax(vendor.positionReading)),
            check("velocity reading", vendor.velocityReading, ours.velocityReading, 1, 2*maxShift,
                  TOLERANCE*getMax(vendor.velocityReading))
        };
        String message = String.join("; ", differences);
        System.out.println((talonFx? "TalonFX ": "SPARK MAX ") + name + ": " + message);
        assertTrue(!message.contains("TOO FAR"), message);

        return vendor;
    }   //compare

    private static double getMax(double[] values)
    {
        double max = 0.0;
        for (double value : values) max = Math.max(max, Math.abs(value));
        return max;
    }   //getMax

    /**
     * This method finds the largest difference between both sides.
     *
     * @param what specifies the name of the values.
     * @param vendor specifies the values of the vendor side.
     * @param ours specifies the values of our side.
     * @param period specifies how many values are averaged.
     * @param maxShift specifies how many values our side may be earlier or later.
     * @param tolerance specifies how large the difference may be.
     * @return the difference as text, contains "TOO FAR" if it is larger than the tolerance or not a number.
     */
    private static String check(String what, double[] vendor, double[] ours, int period, int maxShift, double tolerance)
    {
        double maxDiff = 0.0;
        String text = "";
        for (int i = 0; i + period <= vendor.length; i += period)
        {
            double vendorAverage = getAverage(vendor, i, period);
            double ourAverage = getAverage(ours, i, period);
            // The nearest of the values our side has in that time.
            double min = ourAverage, max = ourAverage;
            for (int j = Math.max(i - maxShift, 0); j <= Math.min(i + maxShift, ours.length - period); j++)
            {
                min = Math.min(min, getAverage(ours, j, period));
                max = Math.max(max, getAverage(ours, j, period));
            }
            double nearest = Math.clamp(vendorAverage, min, max);
            double diff = Math.abs(vendorAverage - nearest);
            if (!(diff < maxDiff))
            {
                maxDiff = diff;
                text = String.format("%s %.3f/%.3f at %d ms", what, vendorAverage, nearest, i);
            }
        }
        return text + (maxDiff <= tolerance? "": String.format(" TOO FAR (tolerance %.3f)", tolerance));
    }   //check

    private static double getAverage(double[] values, int start, int count)
    {
        double sum = 0.0;
        for (int i = start; i < start + count; i++) sum += values[i];
        return sum/count;
    }   //getAverage

    private static TrcMotor.PidParams getVelocityPid(boolean talonFx)
    {
        // The feedforward is in volts per rps on both.
        return talonFx?
            new TrcMotor.PidParams().setPidCoefficients(0.1, 0.1, 0.001, 0.12).setPidControlParams(0.5, false):
            new TrcMotor.PidParams().setPidCoefficients(0.01, 0.02, 0.0001, 0.12).setPidControlParams(0.5, false);
    }   //getVelocityPid

    private static void setPositionPid(TrcMotor motor, boolean talonFx)
    {
        motor.setPositionPidParameters(
            talonFx?
                new TrcMotor.PidParams().setPidCoefficients(3.0, 0.5, 0.5).setPidControlParams(0.05, false):
                new TrcMotor.PidParams().setPidCoefficients(0.3, 0.05, 0.04).setPidControlParams(0.05, false),
            null);
        // With a new target, kD asks a SPARK MAX for full power. Keep that below the limit, which the simulation of REV
        // ignores in reverse (see sparkMaxReverseCurrentLimit).
        if (!talonFx) motor.setCurrentLimit(200.0, 0.0, 0.0);
    }   //setPositionPid

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void power(boolean talonFx)
    {
        compare("power", talonFx, 400, m -> {}, m -> m.setPower(0.3), m -> m.setPower(-0.2));
        compare("full power", talonFx, 600, m -> {}, m -> m.setPower(1.0));
    }   //power

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void velocity(boolean talonFx)
    {
        Recording vendor = compare(
            "velocity", talonFx, 1000, m -> m.setVelocityPidParameters(getVelocityPid(talonFx), null),
            m -> m.setVelocity(20.0), m -> m.setVelocity(8.0));
        assertTrue(getMax(vendor.velocity) > 15.0);
    }   //velocity

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void position(boolean talonFx)
    {
        compare(
            "position", talonFx, 700, m -> setPositionPid(m, talonFx),
            m -> m.setPosition(3.0), m -> m.setPosition(6.0), m -> m.setPosition(4.0));
    }   //position

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void noVoltageCompensation(boolean talonFx)
    {
        compare(
            "power without compensation", talonFx, 500, m -> m.setVoltageCompensationEnabled(null),
            m -> m.setPower(0.5));
        // Without it, the output of the TalonFX is a part of the battery voltage, so are its gains.
        TrcMotor.PidParams pidParams = talonFx?
            new TrcMotor.PidParams().setPidCoefficients(0.01, 0.01, 0.0, 0.01).setPidControlParams(0.5, false):
            getVelocityPid(false);
        compare(
            "velocity without compensation", talonFx, 800,
            m ->
            {
                m.setVoltageCompensationEnabled(null);
                m.setVelocityPidParameters(pidParams, null);
            },
            m -> m.setVelocity(20.0));
    }   //noVoltageCompensation

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void currentLimits(boolean talonFx)
    {
        compare("current limit", talonFx, 600, m -> m.setCurrentLimit(30.0, 30.0, 0.0), m -> m.setPower(1.0));
        if (talonFx)
        {
            compare("stator current limit", true, 600, m -> m.setStatorCurrentLimit(50.0), m -> m.setPower(1.0));
        }
    }   //currentLimits

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void softLimits(boolean talonFx)
    {
        compare(
            "soft limits", talonFx, 800, m -> m.setSoftPositionLimits(-1.0, 2.0, false),
            m -> m.setPower(0.2), m -> m.setPower(-0.2));
    }   //softLimits

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void inverted(boolean talonFx)
    {
        compare(
            "inverted", talonFx, 700,
            m ->
            {
                m.setMotorInverted(true);
                setPositionPid(m, talonFx);
            },
            m -> m.setPosition(3.0));
    }   //inverted

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void positionScale(boolean talonFx)
    {
        // A turret in degrees with a gear ratio of 20. The gains stay in rotations of the motor.
        Recording vendor = compare(
            "position scale", talonFx, 700,
            m ->
            {
                m.setPositionSensorScaleAndOffset(18.0, 0.0);
                setPositionPid(m, talonFx);
            },
            m -> m.setPosition(90.0), m -> m.setPosition(45.0));
        // It may still swing around the target.
        assertEquals(5.0, vendor.position[699], 2.0);
    }   //positionScale

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void nativeProfile(boolean talonFx)
    {
        compare(
            "position profile", talonFx, 700,
            m ->
            {
                setPositionPid(m, talonFx);
                // The tolerance is so large that MAXMotion doesn't plan again: a tiny difference decides when it does.
                m.enableNativeMotionProfile(10.0, 40.0, 0.0, 5.0);
            },
            m -> m.setPosition(3.0), m -> m.setPosition(0.0));
        compare(
            "velocity profile", talonFx, 700,
            m ->
            {
                m.setVelocityPidParameters(getVelocityPid(talonFx), null);
                m.enableNativeMotionProfile(20.0, 40.0, 0.0, 1.0);
            },
            m -> m.setVelocity(15.0));
    }   //nativeProfile

    @ParameterizedTest
    @ValueSource(booleans = {true, false})
    public void follower(boolean talonFx) throws InterruptedException
    {
        int leaderId = nextCanId++, followerId = nextCanId++;
        TrcMotor leader = talonFx?
            new FrcCANTalonFX("leader" + leaderId, leaderId, "can_s0", null):
            new FrcCANSparkMax("leader" + leaderId, leaderId, "can_s0", true, null);
        TrcMotor follower = talonFx?
            new FrcCANTalonFX("follower" + followerId, followerId, "can_s0", null):
            new FrcCANSparkMax("follower" + followerId, followerId, "can_s0", true, null);
        SparkMaxSim[] sparkSims = talonFx? new SparkMaxSim[0]: new SparkMaxSim[]
        {
            new SparkMaxSim(((FrcCANSparkMax) leader).motor, getMotorModel(false, 1)),
            new SparkMaxSim(((FrcCANSparkMax) follower).motor, getMotorModel(false, 1))
        };
        for (TrcMotor motor : new TrcMotor[] {leader, follower})
        {
            configure(motor, m -> {});
            if (talonFx) ((FrcCANTalonFX) motor).motor.getSimState().setSupplyVoltage(BATTERY_VOLTAGE);
        }
        for (SparkMaxSim sparkSim : sparkSims)
        {
            sparkSim.enable();
            sparkSim.setBusVoltage(BATTERY_VOLTAGE);
        }
        follower.follow(leader, true);

        double[] voltage = new double[2];
        for (int i = 0; i < 500; i++)
        {
            if (i % 20 == 0) enableRobot();
            if (i == TALON_CONFIG_TIME) leader.setPower(0.2);
            if (talonFx)
            {
                Thread.sleep(1);
                voltage[0] = ((FrcCANTalonFX) leader).motor.getSimState().getMotorVoltage();
                voltage[1] = ((FrcCANTalonFX) follower).motor.getSimState().getMotorVoltage();
            }
            else
            {
                REVSim.step(Milliseconds.of(1));
                for (int j = 0; j < 2; j++) voltage[j] = sparkSims[j].iterate(RotationsPerSecond.of(0.0)).in(Volts);
            }
        }
        leader.setPower(0.0);
        System.out.println((talonFx? "TalonFX": "SPARK MAX") + " follower: " + voltage[0] + "/" + voltage[1]);
        assertEquals(2.4, voltage[0], VOLTAGE_TOLERANCE);
        // The simulation of REV leaves out the direction of a follower.
        assertEquals(talonFx? -2.4: 2.4, voltage[1], VOLTAGE_TOLERANCE);
        assertTrue(talonFx || ((FrcCANSparkMax) follower).motor.configAccessor.getFollowerModeInverted());
    }   //follower

    @Test
    public void sparkMaxPositionFeedforward()
    {
        Recording vendor = runVendor(
            false, 700,
            m ->
            {
                m.setPositionPidParameters(
                    new TrcMotor.PidParams().setPidCoefficients(0.0, 0.0, 0.0, 0.12).setPidControlParams(0.05, false),
                    null);
                m.enableNativeMotionProfile(10.0, 40.0, 0.0, 100.0);
            },
            m -> m.setPosition(20.0));
        // At 10 rps.
        assertEquals(1.2, vendor.voltage[600], 0.12);
    }   //sparkMaxPositionFeedforward

    @Disabled("Simulation of REV: a SPARK MAX has no current limit in reverse, 105 A flow instead of 20 A.")
    @Test
    public void sparkMaxReverseCurrentLimit()
    {
        compare("reverse current limit", false, 300, m -> m.setCurrentLimit(20.0, 0.0, 0.0), m -> m.setPower(-1.0));
    }   //sparkMaxReverseCurrentLimit

    /**
     * This method checks what FrcSimSparkMax adds to the simulation of REV.
     */
    @Test
    public void simSparkMax()
    {
        DCMotor model = getMotorModel(false, 1);
        double[] reverse = runOurs(
            false, 300, m -> m.setCurrentLimit(20.0, 0.0, 0.0), m -> m.setPower(-1.0)).velocity;
        // 20 A for 300 msec.
        assertEquals(-20.0*model.Kt/INERTIA*0.3/(2.0*Math.PI), reverse[299], 0.05*Math.abs(reverse[299]));

        // It starts at 90 degrees and has hard stops at 0 and 180 degrees.
        TrcSimMechanism mechanism =
            TrcSimMechanism.createRotary(model, 10.0, 100.0*INERTIA, 0.0, 180.0).setState(90.0, 0.0);
        TrcSimMechanism singleMechanism = TrcSimMechanism.createRotary(model, 10.0, 100.0*INERTIA, null, null);
        // The second one follows the first one, the third one moves the same mechanism alone.
        TrcSimMechanism[] mechanisms = {mechanism, null, singleMechanism};
        TrcMotor[] motors = new TrcMotor[mechanisms.length];
        TrcSimulator.shutdown();
        for (int i = 0; i < motors.length; i++)
        {
            int canId = nextCanId++;
            motors[i] = new FrcSimSparkMax("sim" + canId, canId, "can_s0", true, mechanisms[i], null);
            configure(motors[i], m -> {});
        }
        motors[1].follow(motors[0], true);
        // The first read of a signal starts its reports.
        motors[0].getMotorPosition();
        motors[1].getMotorPosition();
        runSteps(50);
        assertEquals(0.0, motors[0].getMotorPosition(), 1e-6);
        assertTrue(!motors[0].isMotorFwdLimitSwitchActive());

        motors[0].setPower(0.3);
        motors[2].setPower(0.3);
        runSteps(15);
        // Two motors have twice the torque.
        assertEquals(2.0, mechanism.getVelocity()/singleMechanism.getVelocity(), 0.2);
        runSteps(1000);
        assertEquals(180.0, mechanism.getPosition(), 0.01);
        // 90 degrees with a gear ratio of 10.
        assertEquals(2.5, motors[0].getMotorPosition(), 0.01);
        assertEquals(2.5, motors[1].getMotorPosition(), 0.01);
        assertTrue(motors[0].isMotorFwdLimitSwitchActive() && !motors[0].isMotorRevLimitSwitchActive());
        // Without an enabled switch, the motor pushes against the hard stop, in both directions.
        double stallCurrent = 0.3*BATTERY_VOLTAGE/model.R;
        assertEquals(stallCurrent, motors[0].getMotorCurrent(), 1.0);
        assertEquals(stallCurrent, motors[1].getMotorCurrent(), 1.0);
        motors[0].setPower(-0.3);
        runSteps(1000);
        assertEquals(0.0, mechanism.getPosition(), 0.01);
        assertTrue(motors[0].isMotorRevLimitSwitchActive());
        assertEquals(stallCurrent, motors[0].getMotorCurrent(), 1.0);
        // An enabled switch keeps it from pushing.
        motors[0].setPower(0.3);
        motors[0].enableMotorFwdLimitSwitch(false);
        runSteps(1000);
        assertEquals(180.0, mechanism.getPosition(), 0.01);
        assertEquals(0.0, motors[0].getMotorCurrent(), 0.01);

        // The sensor follows a mechanism that is moved by hand, also after a reset.
        motors[0].setPower(0.0);
        motors[0].resetMotorPosition(0.0);
        runSteps(50);
        assertEquals(0.0, motors[0].getMotorPosition(), 0.01);
        mechanism.setState(90.0, 0.0);
        runSteps(50);
        assertEquals(-2.5, motors[0].getMotorPosition(), 0.01);
    }   //simSparkMax

    /**
     * This method runs the simulation of REV and TrcSimulator.
     *
     * @param msec specifies for how long.
     */
    private static void runSteps(int msec)
    {
        for (int i = 0; i < msec; i++)
        {
            if (i % 20 == 0) enableRobot();
            REVSim.step(Milliseconds.of(1));
            nanoTime += 1_000_000;
            TrcSimulator.update();
        }
    }   //runSteps

}   //class VendorMotorTest
