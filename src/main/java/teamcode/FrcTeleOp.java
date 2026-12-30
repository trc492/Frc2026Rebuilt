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

package teamcode;

import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;

import teamcode.gamepadprofiles.AndrewProfile;
import teamcode.gamepadprofiles.DefaultProfile;
import teamcode.gamepadprofiles.ProfileSelector;
import teamcode.gamepadprofiles.WynstonProfile;
import teamcode.indicators.RumbleIndicator;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcRobot.RunMode;

/**
 * This class implements the code to run in TeleOp Mode.
 */
public class FrcTeleOp implements TrcRobot.RobotMode
{
    private static final String moduleName = FrcTeleOp.class.getSimpleName();

    //
    // Global objects.
    //
    protected final Robot robot;
    // Shift tracking.
    private char allianceInactiveFirst;
    private Alliance myAlliance;
    private int shiftIndex;
    private Alliance shiftAlliance;
    private boolean rumbled;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object to access all robot hardware and subsystems.
     */
    public FrcTeleOp(Robot robot)
    {
        //
        // Create and initialize global object.
        //
        this.robot = robot;
        // FrcTest extends this class, so this runs twice but the profiles are shared.
        if (robot.profileSelector == null)
        {
            new DefaultProfile(robot);
            new WynstonProfile(robot);
            new AndrewProfile(robot);
            // The dashboard menus list the profiles created above.
            robot.profileSelector = new ProfileSelector(robot);
            if (RobotParams.Preferences.useRumble)
            {
                if (robot.driverGamepad != null)
                {
                    robot.driverRumble = new RumbleIndicator("DriverRumble", robot.driverGamepad);
                }
                if (robot.operatorGamepad != null)
                {
                    robot.operatorRumble = new RumbleIndicator("OperatorRumble", robot.operatorGamepad);
                }
            }
        }
    }   //FrcTeleOp

    //
    // Implements TrcRobot.RunMode interface.
    //

    /**
     * This method is called when the teleop mode is about to start. Typically, you put code that will prepare
     * the robot for start of teleop here such as enabling the gamepads and configuring subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(RunMode prevMode, RunMode nextMode)
    {
        String gameMessage = MatchState.getGameData().orElse("");
        allianceInactiveFirst = !gameMessage.isEmpty()? gameMessage.charAt(0): ' ';
        myAlliance = FrcAuto.autoChoices.alliance;
        shiftIndex = 0;
        shiftAlliance = null;
        rumbled = false;
        //
        // Enabling the gamepads.
        //
        selectGamepadProfiles();
        robot.profileSelector.setControlsEnabled(true);

        if (RobotParams.Preferences.hybridMode)
        {
            // This makes sure that the autonomous stops running when
            // teleop starts running. If you want the autonomous to
            // continue until interrupted by another command, remove
            // this line or comment it out.
            if (robot.m_autonomousCommand != null)
            {
                robot.m_autonomousCommand.cancel();
            }
        }
    }   //startMode

    /**
     * This method is called when teleop mode is about to end. Typically, you put code that will do clean
     * up here such as disabling the gamepads and other subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void stopMode(RunMode prevMode, RunMode nextMode)
    {
        //
        // Disabling the gamepads.
        //
        robot.profileSelector.setControlsEnabled(false);
        if (robot.driverRumble != null) robot.driverRumble.reset();
        if (robot.operatorRumble != null) robot.operatorRumble.reset();
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update. What the gamepads do is in the gamepadprofiles
     * folder, it doesn't need code here.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        if (slowPeriodicLoop)
        {
            if (elapsedTime < RobotParams.Game.TELEOP_PERIOD)
            {
                if (elapsedTime < RobotParams.Game.SHIFTS[shiftIndex])
                {
                    boolean myShift = shiftAlliance == null || shiftAlliance == myAlliance;
                    // While in the current shift, update dashboard with shift time left and which alliance is active.
                    if (allianceInactiveFirst == ' ')
                    {
                        String gameMessage = MatchState.getGameData().orElse("");
                        allianceInactiveFirst =
                            !gameMessage.isEmpty()? gameMessage.charAt(0): ' ';
                    }

                    double shiftTimeLeft = RobotParams.Game.SHIFTS[shiftIndex] - elapsedTime;
                    robot.dashboard.putString(
                        Dashboard.DBKEY_TELEOP_SHIFT_TIME_LEFT,
                        String.format("%s: %.3f", shiftIndex == 5? "EndGame": shiftIndex, shiftTimeLeft));
                    robot.dashboard.putBoolean(
                        Dashboard.DBKEY_TELEOP_RED_SHIFT, myShift && myAlliance == Alliance.RED);
                    robot.dashboard.putBoolean(
                        Dashboard.DBKEY_TELEOP_BLUE_SHIFT, myShift && myAlliance == Alliance.BLUE);

                    if (!rumbled && !myShift &&
                        elapsedTime > RobotParams.Game.SHIFTS[shiftIndex] - RobotParams.Game.SHIFT_THRESHOLD)
                    {
                        if (robot.driverRumble != null) robot.driverRumble.play(RumbleIndicator.SHIFT_STARTING);
                        if (robot.operatorRumble != null) robot.operatorRumble.play(RumbleIndicator.SHIFT_STARTING);
                        rumbled = true;
                    }
                }
                else if (elapsedTime >= RobotParams.Game.SHIFTS[shiftIndex])
                {
                    // Move to the next shift.
                    rumbled = false;
                    shiftIndex++;
                    if (shiftIndex < RobotParams.Game.SHIFTS.length)
                    {
                        if (shiftIndex == RobotParams.Game.SHIFTS.length - 1)
                        {
                            // End Game period, both alliances are active.
                            shiftAlliance = null;
                        }
                        else if (shiftIndex % 2 == 0)
                        {
                            shiftAlliance = allianceInactiveFirst == 'R'? Alliance.RED: Alliance.BLUE;
                        }
                        else
                        {
                            shiftAlliance = allianceInactiveFirst == 'R'? Alliance.BLUE: Alliance.RED;
                        }
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Shift[" + shiftIndex + "]: " + shiftAlliance);
                    }
                }
            }
        }
    }   //periodic

    /**
     * This method selects the gamepad profiles when the mode starts.
     */
    protected void selectGamepadProfiles()
    {
        robot.profileSelector.selectProfiles(
            robot.profileSelector.getDriverId(), robot.profileSelector.getOperatorId());
    }   //selectGamepadProfiles

}   //class FrcTeleOp
