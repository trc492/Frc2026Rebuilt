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
import teamcode.subsystems.Climber;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Shooter;
import trclib.drivebase.TrcDriveBase.DriveOrientation;
import trclib.driverio.TrcGamepad;
import trclib.driverio.TrcGamepad.AnalogType;
import trclib.driverio.TrcGamepad.ButtonType;

/**
 * This class creates the default gamepad profiles, one for the driver and one for the operator: what the buttons and
 * the sticks do. The profiles of the people are copies of them and only register the differences.
 *
 * To add a person, follow the steps below:
 * 1. Create a class like AndrewProfile. A driver creates a profile on robot.driverGamepad, an operator on
 *    robot.operatorGamepad. Somebody who does both creates both.
 * 2. Instantiate it in FrcTeleOp. It is then in the dashboard menu.
 * 3. To select it at the start, set RobotParams.Preferences.driverId or operatorId to its ID.
 */
public class DefaultProfile
{
    public static final String ID = "Default";

    private final Robot robot;

    /**
     * Constructor: Creates an instance of the object. The subsystems and the auto tasks must already be created.
     *
     * @param robot specifies the robot object.
     */
    public DefaultProfile(Robot robot)
    {
        this.robot = robot;

        if (robot.driverGamepad != null)
        {
            createDriverProfile(robot.driverGamepad);
        }

        if (robot.operatorGamepad != null)
        {
            createOperatorProfile(robot.operatorGamepad);
        }
    }   //DefaultProfile

    /**
     * This method creates the driver profile.
     *
     * @param gamepad specifies the driver's gamepad.
     */
    private void createDriverProfile(TrcGamepad gamepad)
    {
        gamepad.createProfile(ID)
            .setStartHandler(() -> robot.robotDriveBase.setDriveOrientation(DriveOrientation.Field))
            .setAltFuncButton(ButtonType.LeftBumper)
            // Left stick moves the robot, right stick turns it.
            .registerAnalogControl(
                DriveBase.AnalogAction.DriveXYTurn, AnalogType.LeftStickY, AnalogType.LeftStickX,
                AnalogType.RightStickX)
            .registerButtonAction(
                ButtonType.B, DriveBase.ButtonAction.ResetFieldForward, DriveBase.ButtonAction.ToggleDriveMode)
            .registerButtonHandler(ButtonType.X, robot::turtle, null)
            .registerButtonAction(ButtonType.X, null, DriveBase.ButtonAction.XMode)
            .registerHoldAction(ButtonType.RightBumper, DriveBase.ButtonAction.SetSlowDrive)
            .registerHoldAction(ButtonType.LeftTriggerButton, Intake.ButtonAction.SetIntake)
            // Drive slowly while shooting.
            .registerHoldAction(
                ButtonType.RightTriggerButton, Shooter.ButtonAction.SetAutoShoot, Shooter.ButtonAction.SetManualShoot)
            .registerHoldAction(ButtonType.RightTriggerButton, DriveBase.ButtonAction.SetSlowDrive)
            .registerButtonAction(ButtonType.DpadUp, DriveBase.ButtonAction.LockHeadingForward)
            .registerButtonAction(ButtonType.DpadDown, DriveBase.ButtonAction.LockHeadingBackward)
            .registerButtonAction(ButtonType.DpadLeft, DriveBase.ButtonAction.LockHeadingLeft)
            .registerButtonAction(ButtonType.DpadRight, DriveBase.ButtonAction.LockHeadingRight)
            .registerButtonHandler(ButtonType.Back, this::cancelAllAndZeroCalibrate)
            .registerButtonAction(ButtonType.Start, Shooter.ButtonAction.ToggleGoalTracking);
        if (robot.pathingMgr != null)
        {
            gamepad.getProfile(ID).setAnyButtonHandler(this::alignButtonEvent);
        }
    }   //createDriverProfile

    /**
     * This method drives to the climb position while the driver holds the A button.
     *
     * @param button specifies the button.
     * @param pressed specifies true if the button is pressed, false if it is released.
     * @return false to let the other buttons do their actions.
     */
    private boolean alignButtonEvent(ButtonType button, boolean pressed)
    {
        if (button == ButtonType.A)
        {
            if (pressed) robot.robotDriveBase.startClimbAlign(); else robot.robotDriveBase.cancelClimbAlign();
        }

        return false;
    }   //alignButtonEvent

    /**
     * This method creates the operator profile.
     *
     * @param gamepad specifies the operator's gamepad.
     */
    private void createOperatorProfile(TrcGamepad gamepad)
    {
        gamepad.createProfile(ID)
            .setAltFuncButton(ButtonType.LeftBumper)
            // With AltFunc, the sticks and the triggers move the subsystems without PID control.
            .registerAnalogControl(
                Shooter.AnalogAction.Pan, Shooter.AnalogAction.ManualPan, AnalogType.RightStickX)
            .registerAnalogControl(
                Shooter.AnalogAction.Tilt, Shooter.AnalogAction.ManualTilt, AnalogType.LeftStickY)
            .registerAnalogControl(
                Climber.AnalogAction.Climb, Climber.AnalogAction.ManualClimb, AnalogType.Triggers)
            .registerButtonAction(ButtonType.A, Intake.ButtonAction.ToggleIntake)
            .registerButtonAction(ButtonType.B, Shooter.ButtonAction.ToggleGoalTracking)
            .registerHoldAction(ButtonType.X, Shooter.ButtonAction.SetUnjam)
            .registerHoldAction(
                ButtonType.Y, Shooter.ButtonAction.SetAutoShoot, Shooter.ButtonAction.SetManualShoot)
            .registerButtonHandler(ButtonType.RightBumper, robot::turtle)
            .registerButtonAction(
                ButtonType.DpadUp, Climber.ButtonAction.Extend, Climber.ButtonAction.AutoClimbDepot)
            .registerButtonAction(
                ButtonType.DpadDown, Climber.ButtonAction.Retract, Climber.ButtonAction.AutoClimbOutpost)
            .registerHoldAction(
                ButtonType.DpadLeft, Shooter.ButtonAction.SetFeederReverse, Shooter.ButtonAction.SetFeederForward)
            .registerHoldAction(
                ButtonType.DpadRight, Shooter.ButtonAction.SetTransferIntake, Shooter.ButtonAction.SetTransferEject)
            .registerButtonHandler(ButtonType.Back, this::cancelAllAndZeroCalibrate)
            .registerButtonHandler(ButtonType.Start, robot::cancelAll);
    }   //createOperatorProfile

    /**
     * This method cancels all operations and zero calibrates the subsystems.
     */
    private void cancelAllAndZeroCalibrate()
    {
        robot.cancelAll();
        robot.zeroCalibrate(null, null);
    }   //cancelAllAndZeroCalibrate

}   //class DefaultProfile
