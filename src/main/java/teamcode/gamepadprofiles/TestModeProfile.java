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

package teamcode.gamepadprofiles;

import teamcode.FrcTest;
import teamcode.Robot;
import teamcode.subsystems.Climber;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Shooter;
import trclib.driverio.TrcGamepad;
import trclib.driverio.TrcGamepad.ButtonType;

/**
 * This class creates the gamepad profiles for Test mode. They are copies of the profile of each driver and operator, so
 * buttons a test doesn't use work as in TeleOp. Their IDs are the ID of the copied profile plus one of the constants
 * below.
 */
public class TestModeProfile
{
    // For both gamepads.
    public static final String NO_STICKS = ".NoSticks";
    // For the driver's gamepad.
    public static final String TUNE_DRIVE_PID = ".TuneDrivePid";
    // For the operator's gamepad.
    public static final String TUNE_SUBSYSTEM = ".TuneSubsystem";
    public static final String TUNE_SHOOT_TABLE = ".TuneShootTable";

    /**
     * Constructor: Creates an instance of the object. The profiles of the people must already be created.
     *
     * @param robot specifies the robot object.
     * @param test specifies the test mode object that does what the buttons ask for.
     */
    public TestModeProfile(Robot robot, FrcTest test)
    {
        if (robot.driverController != null)
        {
            createDriverProfiles(robot.driverController, test);
        }

        if (robot.operatorController != null)
        {
            createOperatorProfiles(robot.operatorController, test);
        }
    }   //TestModeProfile

    /**
     * This method creates the test profiles for every driver.
     *
     * @param gamepad specifies the driver's gamepad.
     * @param test specifies the test mode object.
     */
    private void createDriverProfiles(TrcGamepad gamepad, FrcTest test)
    {
        for (String driverId: gamepad.getProfileIds())
        {
            // The sticks must not fight with a test that drives the robot by itself.
            gamepad.createProfile(driverId + NO_STICKS, driverId)
                .registerAnalogControl(DriveBase.AnalogAction.DriveXYTurn)
                .registerAnalogControl(DriveBase.AnalogAction.DriveLeftRightWheels);
            gamepad.createProfile(driverId + TUNE_DRIVE_PID, driverId + NO_STICKS)
                .registerButtonHandler(ButtonType.Start, test::tuneDrivePid);
        }
    }   //createDriverProfiles

    /**
     * This method creates the test profiles for every operator.
     *
     * @param gamepad specifies the operator's gamepad.
     * @param test specifies the test mode object.
     */
    private void createOperatorProfiles(TrcGamepad gamepad, FrcTest test)
    {
        for (String operatorId: gamepad.getProfileIds())
        {
            gamepad.createProfile(operatorId + NO_STICKS, operatorId)
                .registerAnalogControl(Shooter.AnalogAction.Pan)
                .registerAnalogControl(Shooter.AnalogAction.Tilt)
                .registerAnalogControl(Climber.AnalogAction.Climb);
            gamepad.createProfile(operatorId + TUNE_SUBSYSTEM, operatorId)
                .registerButtonHandler(ButtonType.A, test::toggleTuneSubsystem)
                .registerButtonHandler(ButtonType.DpadUp, () -> test.moveTuneSubsystem(true))
                .registerButtonHandler(ButtonType.DpadDown, () -> test.moveTuneSubsystem(false))
                .registerButtonHandler(ButtonType.Start, test::commitTuneParams, test::loadTuneParams);
            gamepad.createProfile(operatorId + TUNE_SHOOT_TABLE, operatorId)
                .registerButtonHandler(ButtonType.A, test::aimShooters)
                .registerHoldAction(ButtonType.B, Shooter.ButtonAction.SetManualFeed);
        }
    }   //createOperatorProfiles

}   //class TestModeProfile
