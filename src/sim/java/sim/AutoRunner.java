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

package sim;

import org.wpilib.driverstation.Alliance;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

import teamcode.FrcAuto;
import trclib.simulation.TrcSimMotor;
import trclib.simulation.TrcSimulator;

/**
 * This class runs whole autonomous modes on the simulated robot, one after the other in the same program and as fast as
 * the computer can, and calls a listener in between. TrcSimAutoRunner has no listener and can't be used from here.
 */
final class AutoRunner
{
    private static final int PACKET_PERIOD = 20;                // in msec
    private static final int DISABLED_TIME = 1000;              // in msec, before and after the autonomous
    private static final int AUTO_TIME = 20000;                 // in msec
    // The main loop of the real time simulation wakes up this much late.
    private static final double MAX_COMMAND_DELAY = 0.002;      // in seconds

    /**
     * This interface is called while the autonomous runs.
     */
    interface StepListener
    {
        /**
         * This method is called every millisecond. The robot is not at its start position in the first few.
         *
         * @param time specifies the time since the start of the autonomous in msec.
         */
        void step(int time);
    }   //interface StepListener

    /**
     * Constructor: Creates an instance of the object. The robot must be completely created.
     *
     * @param alliance specifies the alliance, null to use the one of the dashboard.
     */
    AutoRunner(Alliance alliance)
    {
        FrcAuto.autoChoices.fetchChoices();
        if (alliance != null) FrcAuto.autoChoices.alliance = alliance;
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAllianceStationId(
            FrcAuto.autoChoices.alliance == Alliance.RED? AllianceStationID.RED_1: AllianceStationID.BLUE_1);
        for (OpModeOption option : DriverStationSim.getOpModeOptions())
        {
            if (option.getMode() == RobotMode.AUTONOMOUS) DriverStationSim.setOpMode(option.id);
        }
        DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    }   //AutoRunner

    /**
     * This method runs one autonomous: disabled for 1 s, 20 s of autonomous, disabled again. The mechanisms start where
     * they were when the robot was created.
     *
     * @param seed specifies the seed of the timing variation, null for perfect timing. The same seed gives the same
     *        run.
     * @param listener specifies the listener, null if none.
     */
    void run(Long seed, StepListener listener)
    {
        TrcSimMotor.setTimingVariation(seed, MAX_COMMAND_DELAY);
        TrcSimulator.resetMechanisms();

        for (int time = -DISABLED_TIME; time < AUTO_TIME + DISABLED_TIME; time++)
        {
            boolean enabled = time >= 0 && time < AUTO_TIME;

            if (time%PACKET_PERIOD == 0)
            {
                DriverStationSim.setEnabled(enabled);
                DriverStationSim.notifyNewData();
            }
            SimHooks.stepTiming(0.001);
            if (enabled && listener != null) listener.step(time);
        }
    }   //run

}   //class AutoRunner
