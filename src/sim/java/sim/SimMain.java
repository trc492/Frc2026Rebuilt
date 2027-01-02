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

import frclib.motor.FrcMotorActuator;
import teamcode.FrcAuto;
import teamcode.Robot;
import teamcode.Simulation;
import trclibsim.TrcSimAutoProgram;

/**
 * This class is the main program of "gradlew run -PsimAuto=...", which runs the autonomous of this robot faster than
 * real time. TrcSimAutoProgram describes the options and does the work. In addition:
 * - -PsimRev=true: a SPARK MAX runs on the simulated firmware of REV, which takes about 10 times longer than all the
 *   rest. Without it, it is a TrcSimMotor. The timing variation of search and tune doesn't reach the firmware.
 */
public final class SimMain
{
    private static volatile Robot robot;

    /**
     * Constructor: Creates an instance of the object. It is private because this class only has static methods.
     */
    private SimMain()
    {
    }   //SimMain

    /**
     * This method creates the robot.
     *
     * @return created robot.
     */
    private static Robot createRobot()
    {
        FrcMotorActuator.setRevFirmwareEnabled(Boolean.getBoolean("simRev"));
        robot = new Robot();
        return robot;
    }   //createRobot

    /**
     * This method reads the autonomous choices and returns what the simulation has to know about the robot.
     *
     * @param alliance specifies the alliance, null to use the one of the dashboard.
     * @return parameters of the simulation.
     */
    private static TrcSimAutoProgram.Params fetchParams(Alliance alliance)
    {
        if (robot.robotBase == null)
        {
            throw new IllegalStateException("The robot has no drive base (see RobotParams.Preferences).");
        }

        FrcAuto.autoChoices.fetchChoices();
        if (alliance != null) FrcAuto.autoChoices.alliance = alliance;

        return new TrcSimAutoProgram.Params()
            .setAlliance(FrcAuto.autoChoices.alliance)
            .setDriveBase(robot.robotBase.driveBase)
            .setPurePursuitDrive(
                robot.robotBase.purePursuitDrive, robot.robotInfo.baseParams, robot.robotInfo.ppdFollowingDistance);
    }   //fetchParams

    /**
     * This method is the main program.
     *
     * @param args specifies the command line arguments, not used.
     */
    public static void main(String... args)
    {
        // The noise of the cameras would hide small differences between the tuned values.
        if ("tune".equals(System.getProperty("simAuto"))) Simulation.disableCameras();
        TrcSimAutoProgram.start(SimMain::createRobot, SimMain::fetchParams);
    }   //main

}   //class SimMain
