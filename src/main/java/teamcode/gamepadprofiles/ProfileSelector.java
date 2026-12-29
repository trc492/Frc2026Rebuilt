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

import frclib.driverio.FrcChoiceMenu;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.driverio.TrcGamepad;

/**
 * This class selects the profiles of both gamepads. The dashboard has a menu for each gamepad with the profiles that
 * exist when this object is created. RobotParams.Preferences.driverId and operatorId are selected at the start. Like
 * the auto choices, a change on the dashboard is read when the choices are submitted. It takes effect when the next
 * robot mode starts.
 */
public class ProfileSelector
{
    // Dashboard line that shows the last button event.
    private static final int EVENT_DISPLAY_LINE = 15;

    private final Robot robot;
    // Null if the robot doesn't have the gamepad.
    private final FrcChoiceMenu<String> driverMenu;
    private final FrcChoiceMenu<String> operatorMenu;
    // Profiles chosen for the next robot mode, null if the robot doesn't have the gamepad.
    private String driverId = null;
    private String operatorId = null;

    /**
     * Constructor: Creates an instance of the object. The profiles for the menus must already be created.
     *
     * @param robot specifies the robot object.
     */
    public ProfileSelector(Robot robot)
    {
        this.robot = robot;
        driverMenu = robot.driverController != null?
            createMenu(
                robot.driverController, Dashboard.DBKEY_TELEOP_DRIVER_PROFILE, RobotParams.Preferences.driverId):
            null;
        operatorMenu = robot.operatorController != null?
            createMenu(
                robot.operatorController, Dashboard.DBKEY_TELEOP_OPERATOR_PROFILE,
                RobotParams.Preferences.operatorId):
            null;
        fetchChoices();
    }   //ProfileSelector

    /**
     * This method creates the dashboard menu that selects a profile of a gamepad.
     *
     * @param gamepad specifies the gamepad.
     * @param menuKey specifies the dashboard key of the menu.
     * @param defaultId specifies the ID of the profile that is selected at the start.
     * @return created menu.
     */
    private FrcChoiceMenu<String> createMenu(TrcGamepad gamepad, String menuKey, String defaultId)
    {
        FrcChoiceMenu<String> menu = new FrcChoiceMenu<>(menuKey);
        String[] ids = gamepad.getProfileIds();

        // Throws an exception if there is no such profile.
        gamepad.selectProfile(defaultId);
        for (int i = 0; i < ids.length; i++)
        {
            menu.addChoice(ids[i], ids[i], ids[i].equals(defaultId), i == ids.length - 1);
        }
        gamepad.setEventDisplayLine(EVENT_DISPLAY_LINE);

        return menu;
    }   //createMenu

    /**
     * This method reads the profiles chosen on the dashboard. If one has changed, it prints what its buttons and sticks
     * do. That takes time, so call it before the match.
     */
    public void fetchChoices()
    {
        driverId = fetchChoice(robot.driverController, driverMenu, driverId);
        operatorId = fetchChoice(robot.operatorController, operatorMenu, operatorId);
    }   //fetchChoices

    /**
     * This method reads the profile chosen for a gamepad on the dashboard.
     *
     * @param gamepad specifies the gamepad, null if the robot doesn't have it.
     * @param menu specifies the dashboard menu of the gamepad, null if the robot doesn't have it.
     * @param prevId specifies the ID of the profile that was chosen before, null if none.
     * @return profile ID, null if the robot doesn't have the gamepad.
     */
    private String fetchChoice(TrcGamepad gamepad, FrcChoiceMenu<String> menu, String prevId)
    {
        String id = null;

        if (gamepad != null)
        {
            id = menu.getCurrentChoiceObject();
            if (!id.equals(prevId))
            {
                gamepad.getProfile(id).traceProfile();
            }
        }

        return id;
    }   //fetchChoice

    /**
     * This method returns the ID of the chosen driver profile.
     *
     * @return profile ID, null if the robot doesn't have the gamepad.
     */
    public String getDriverId()
    {
        return driverId;
    }   //getDriverId

    /**
     * This method returns the ID of the chosen operator profile.
     *
     * @return profile ID, null if the robot doesn't have the gamepad.
     */
    public String getOperatorId()
    {
        return operatorId;
    }   //getOperatorId

    /**
     * This method selects the gamepad profiles.
     *
     * @param driverProfileId specifies the driver profile, not used if the robot doesn't have the gamepad.
     * @param operatorProfileId specifies the operator profile, not used if the robot doesn't have the gamepad.
     */
    public void selectProfiles(String driverProfileId, String operatorProfileId)
    {
        if (robot.driverController != null)
        {
            robot.driverController.selectProfile(driverProfileId);
        }

        if (robot.operatorController != null)
        {
            robot.operatorController.selectProfile(operatorProfileId);
        }
    }   //selectProfiles

    /**
     * This method enables or disables the controls of both gamepads.
     *
     * @param enabled specifies true to enable the controls, false to disable.
     */
    public void setControlsEnabled(boolean enabled)
    {
        if (robot.driverController != null)
        {
            robot.driverController.setControlsEnabled(enabled);
        }

        if (robot.operatorController != null)
        {
            robot.operatorController.setControlsEnabled(enabled);
        }
    }   //setControlsEnabled

}   //class ProfileSelector
