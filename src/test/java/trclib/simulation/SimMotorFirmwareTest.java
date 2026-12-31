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

package trclib.simulation;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;

import trclib.controller.TrcPidController.PidCoefficients;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.timer.TrcTimer;

/**
 * This class implements unit tests for what the simulated motor does like the firmware of a TalonFX or SPARK MAX. The
 * flywheel is so heavy that its motor practically stands still, unless a test needs it to turn.
 */
public class SimMotorFirmwareTest
{
    private static final double HEAVY       = 1000.0;   //in kg*m^2
    private static final double TOLERANCE   = 0.5;      //in amperes
    // The current that a TalonFX really allows, as a part of its limit.
    private static final double TALON_LIMIT = 0.975;

    private long nanoTime;

    @BeforeEach
    public void setUp()
    {
        nanoTime = 0;
        TrcTimer.setPlatformTimeSource(() -> nanoTime);
        TrcSimMotor.setTimingVariation(null, 0.0);
    }   //setUp

    @AfterEach
    public void tearDown()
    {
        TrcSimMotor.setTimingVariation(null, 0.0);
        TrcSimulator.shutdown();
        TrcTimer.setPlatformTimeSource(null);
    }   //tearDown

    private TrcSimMotor createMotor(boolean talonFx, double inertia)
    {
        TrcSimMotor motor = new TrcSimMotor(
            "motor", TrcSimMechanism.createFlywheel(DCMotor.getKrakenX60(1), 1.0, inertia));
        motor.setPidOutputInVolts(talonFx);
        return motor;
    }   //createMotor

    private void run(int msec)
    {
        for (int i = 0; i < msec; i++)
        {
            nanoTime += 1_000_000;
            TrcSimulator.update();
        }
    }   //run

    private static double getSupplyCurrent(TrcSimMotor motor)
    {
        return motor.getMotorCurrent()*motor.getMotorPower();
    }   //getSupplyCurrent

    @Test
    public void factoryDefaultsLimitMotorCurrent()
    {
        TrcSimMotor talonFx = createMotor(true, HEAVY), sparkMax = createMotor(false, HEAVY);
        talonFx.setMotorPower(1.0);
        sparkMax.setMotorPower(1.0);
        run(200);
        assertEquals(120.0*TALON_LIMIT, talonFx.getMotorCurrent(), TOLERANCE);
        assertEquals(80.0, sparkMax.getMotorCurrent(), TOLERANCE);
        // Current times resistance is the voltage of a motor that stands still.
        assertEquals(80.0*DCMotor.getKrakenX60(1).R/TrcSimulator.getBatteryVoltage(), sparkMax.getMotorPower(), 0.01);

        talonFx.setStatorCurrentLimit(30.0);
        run(10);
        assertEquals(30.0*TALON_LIMIT, talonFx.getMotorCurrent(), TOLERANCE);
        talonFx.resetFactoryDefault();
        talonFx.setMotorPower(1.0);
        run(10);
        assertEquals(120.0*TALON_LIMIT, talonFx.getMotorCurrent(), TOLERANCE);
    }   //factoryDefaultsLimitMotorCurrent

    @Test
    public void talonFxSupplyLimitActsAtOnce()
    {
        TrcSimMotor motor = createMotor(true, HEAVY);
        motor.setCurrentLimit(20.0, 10.0, 0.2);
        motor.setMotorPower(1.0);
        double maxCurrent = 0.0;
        for (int i = 0; i < 200; i++)
        {
            run(1);
            maxCurrent = Math.max(maxCurrent, getSupplyCurrent(motor));
        }
        assertEquals(20.0*TALON_LIMIT, maxCurrent, TOLERANCE);
        run(100);
        assertEquals(10.0*TALON_LIMIT, getSupplyCurrent(motor), TOLERANCE);
    }   //talonFxSupplyLimitActsAtOnce

    @Test
    public void lowerSupplyLimitNeedsUpperLimitFirst()
    {
        // At its stator limit of 120 A, the motor takes 39 A from the battery: between the two limits.
        TrcSimMotor motor = createMotor(true, HEAVY);
        motor.setCurrentLimit(100.0, 20.0, 0.1);
        motor.setMotorPower(1.0);
        run(500);
        assertTrue(getSupplyCurrent(motor) > 35.0);
    }   //lowerSupplyLimitNeedsUpperLimitFirst

    @Test
    public void sparkMaxLimitIsForMotorCurrent()
    {
        TrcSimMotor motor = createMotor(false, HEAVY);
        motor.setCurrentLimit(40.0, 0.0, 0.0);
        motor.setMotorPower(1.0);
        run(100);
        assertEquals(40.0, motor.getMotorCurrent(), TOLERANCE);
    }   //sparkMaxLimitIsForMotorCurrent

    @Test
    public void repeatedCommandsAreNotHeldBack()
    {
        TrcSimMotor motor = createMotor(true, HEAVY);
        run(100);
        motor.setMotorPower(0.1);
        run(1);
        assertEquals(0.0, motor.getMotorPower(), 1e-9);
        // A new command each step must not restart the delay of 2 steps.
        motor.setMotorPower(0.2);
        run(1);
        assertTrue(motor.getMotorPower() > 0.0);
    }   //repeatedCommandsAreNotHeldBack

    @Test
    public void integralIsInSecondsForBothControllers()
    {
        // The motor stands still 10 rotations from its target for 100 ms.
        TrcSimMotor talonFx = createMotor(true, HEAVY), sparkMax = createMotor(false, HEAVY);
        talonFx.setMotorPositionPidCoefficients(new PidCoefficients(0.0, 0.05, 0.0));
        sparkMax.setMotorPositionPidCoefficients(new PidCoefficients(0.0, 0.05, 0.0));
        run(100);
        talonFx.setMotorPosition(10.0, null, 0.0, 0.0);
        sparkMax.setMotorPosition(10.0, null, 0.0, 0.0);
        run(100);
        assertEquals(0.05, talonFx.getMotorPower(), 0.001);
        assertEquals(0.05, sparkMax.getMotorPower(), 0.001);
    }   //integralIsInSecondsForBothControllers

    @Test
    public void softwarePidNeedsNoPidOfController()
    {
        for (boolean talonFx : new boolean[] {true, false})
        {
            TrcSimMotor motor = createMotor(talonFx, 0.001);
            motor.setBrakeModeEnabled(true);
            motor.setPositionPidParameters(
                new TrcMotor.PidParams().setPidCoefficients(0.02, 0.0, 0.002).setPidControlParams(0.2, true), null);
            assertEquals(0.0, motor.getMotorPositionPidCoefficients().kP);
            motor.setPosition(20.0);
            for (int i = 0; i < 300; i++)
            {
                run(10);
                TrcTaskMgr.executeTaskType(TrcTaskMgr.TaskType.OUTPUT_TASK, TrcRobot.RunMode.TELEOP_MODE, false);
            }
            assertEquals(20.0, motor.getMechanism().getMotorPosition(), 0.5);
            motor.cancel();
        }
    }   //softwarePidNeedsNoPidOfController

    @Test
    public void readingsChangeOncePerReport()
    {
        TrcSimMotor talonFx = createMotor(true, 0.001), sparkMax = createMotor(false, 0.001);
        talonFx.setMotorPower(0.5);
        sparkMax.setMotorPower(0.5);
        run(100);
        assertEquals(20, countReports(talonFx));
        assertEquals(10, countReports(sparkMax));

        talonFx.resetMotorPosition(0.0);
        assertEquals(0.0, talonFx.getMotorPosition(), 1e-9);
    }   //readingsChangeOncePerReport

    private int countReports(TrcSimMotor motor)
    {
        int count = 0;
        double prevPosition = motor.getMotorPosition();
        for (int i = 0; i < 200; i++)
        {
            run(1);
            double position = motor.getMotorPosition();
            if (position != prevPosition) count++;
            prevPosition = position;
        }
        return count;
    }   //countReports

}   //class SimMotorFirmwareTest
