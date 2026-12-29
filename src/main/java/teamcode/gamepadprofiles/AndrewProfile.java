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

import teamcode.Robot;
import teamcode.subsystems.Intake;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.driverio.TrcGamepad.ButtonType;

/**
 * This class creates the gamepad profile of Andrew, a driver. It is the default driver profile except for what is
 * registered here.
 */
public class AndrewProfile
{
    public static final String ID = "Andrew";

    /**
     * Constructor: Creates an instance of the object. DefaultProfile must already be created.
     *
     * @param robot specifies the robot object.
     */
    public AndrewProfile(Robot robot)
    {
        if (robot.driverController != null)
        {
            robot.driverController.createProfile(ID, DefaultProfile.ID)
                .setStartHandler(() -> robot.robotDriveBase.setDriveOrientation(DriveOrientation.Robot))
                .setExponent(1)
                .registerButtonAction(ButtonType.LeftTriggerButton, Intake.ButtonAction.ToggleIntake);
        }
    }   //AndrewProfile

}   //class AndrewProfile
