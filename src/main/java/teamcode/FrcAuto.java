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
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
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

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frclib.driverio.FrcChoiceMenu;
import frclib.driverio.FrcMatchInfo;
import frclib.driverio.FrcDashboard;
import teamcode.autocommands.CmdRebuiltAuto;
import teamcode.autocommands.CmdDcmpAuto;
import teamcode.autocommands.CmdDisruptAuto;
import teamcode.autotasks.TaskAutoClimb;
import teamcode.autotasks.TaskAutoClimb.ClimbSide;
import trclib.command.CmdPidDrive;
import trclib.command.CmdPurePursuitDrive;
import trclib.command.CmdTimedDrive;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcRobot.RunMode;

/**
 * This class implements the code to run in Autonomous Mode.
 */
public class FrcAuto implements TrcRobot.RobotMode
{
    private static final String moduleName = FrcAuto.class.getSimpleName();
    //
    // Global constants.
    //

    //
    // Auto choices enums.
    //
    public enum AutoStrategy
    {
        REBUILT_AUTO,
        DCMP_AUTO,
        DISRUPT_AUTO,
        PP_DRIVE,
        PID_DRIVE,
        TIMED_DRIVE,
        HYBRID_MODE_AUTO,
        DO_NOTHING
    }   //enum AutoStrategy

    public enum AutoStartPos
    {
        START_POS_OUTPOST(0),
        START_POS_CENTER(1),
        START_POS_DEPOT(2);
        // The value can be used as index into arrays if necessary.
        public int value;
        AutoStartPos(int value)
        {
            this.value = value;
        }   //AutoStartPos
    }   //enum AutoStartPos

    // Specifies what side we want to move to after shooting preloads
    public enum MoveTo
    {
        NONE,
        OUTPOST,
        DEPOT
    }   //enum MoveTo

    // Specifies what we want to do when going to the neutral zone
    public enum PassBack
    {
        NONE,
        HOARD,
        PASS_BACK
    }   //enum PassBack

    // Specifies what type of auto we want to run
    public enum Type
    {
        TRENCH,
        BUMP,
        CENTER
    }   //enum Type

    // Specifies how far we want to sweep in the neutral zone
    public enum SweepDistance
    {
        STANDARD,
        PUSH_FUEL,
        SHALLOW_SWEEP
    }   //enum SweepDistance

    /**
     * This class encapsulates all user choices for autonomous mode from the smart dashboard.
     *
     * To add an autonomous choice, follow the steps below:
     * 1. Add a DBKEY string constant.
     * 2. If the choice is a choice menu, create a FrcChoiceMenu variable for it, create the enum type if necessary,
     *    add code to create the FrcChoiceMenu object and add choices to it.
     * 3. Publish the new choice to the Dashboard (refreshKey) with its default value if necessary.
     * 4. Add a getter method for the new choice.
     * 5. Add an entry of the new choice to the toString method.
     */
    public static class AutoChoices
    {
        private final FrcDashboard dashboard = FrcDashboard.getInstance();
        // Choice menus
        private final FrcChoiceMenu<DriverStation.Alliance> allianceMenu;
        private final FrcChoiceMenu<AutoStrategy> autoStrategyMenu;
        private final FrcChoiceMenu<AutoStartPos> autoStartPosMenu;

        private final FrcChoiceMenu<MoveTo> moveToChoiceMenu;
        private final FrcChoiceMenu<PassBack> passBackChoiceMenu;
        private final FrcChoiceMenu<TaskAutoClimb.ClimbSide> climbSideChoiceMenu;
        private final FrcChoiceMenu<Type> typeChoiceMenu;
        private final FrcChoiceMenu<SweepDistance> sweepDistanceChoiceMenu;

        public Alliance alliance;
        public AutoStrategy strategy;
        public AutoStartPos startPos;
        public double startDelay;
        public boolean depotPickup;
        public boolean outpostPickup;
        public boolean neutralZonePickup;
        public MoveTo moveTo;
        public PassBack passback;
        public boolean doClimb;
        public ClimbSide climbSide;
        public double neutralZoneCycles;
        public Type autoType;
        public SweepDistance sweepDistance;

        public String pathFile;
        public double xDriveDistance;
        public double yDriveDistance;
        public double turnAngle;
        public double driveTime;
        public double drivePower;

        public AutoChoices()
        {
            //
            // Create autonomous mode specific choice menus.
            //
            allianceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_ALLIANCE);
            autoStrategyMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_STRATEGY);
            autoStartPosMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_START_POS);

            moveToChoiceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_MOVE_TO);
            passBackChoiceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_PASS_BACK);
            climbSideChoiceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_CLIMB_SIDE);
            typeChoiceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_TYPE);
            sweepDistanceChoiceMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_AUTO_SWEEP_DISTANCE);
            //
            // Populate autonomous mode choice menus.
            //
            allianceMenu.addChoice("Red", DriverStation.Alliance.Red);
            allianceMenu.addChoice("Blue", DriverStation.Alliance.Blue, true, true);

            if (RobotParams.Preferences.hybridMode)
            {
                autoStrategyMenu.addChoice("Hybrid-mode Auto", AutoStrategy.HYBRID_MODE_AUTO);
            }
            else
            {
                autoStrategyMenu.addChoice("Rebuilt Auto", AutoStrategy.REBUILT_AUTO, false, false);
                autoStrategyMenu.addChoice("DCMP Auto", AutoStrategy.DCMP_AUTO, true, false);
                autoStrategyMenu.addChoice("Disrupt Auto", AutoStrategy.DISRUPT_AUTO);
                autoStrategyMenu.addChoice("Pure Pursuit Drive", AutoStrategy.PP_DRIVE);
                autoStrategyMenu.addChoice("PID Drive", AutoStrategy.PID_DRIVE);
                autoStrategyMenu.addChoice("Timed Drive", AutoStrategy.TIMED_DRIVE);
            }
            autoStrategyMenu.addChoice("Do Nothing", AutoStrategy.DO_NOTHING, false, true);

            autoStartPosMenu.addChoice("Start Position Outpost", AutoStartPos.START_POS_OUTPOST, true, false);
            autoStartPosMenu.addChoice("Start Position Center", AutoStartPos.START_POS_CENTER);
            autoStartPosMenu.addChoice("Start Position Depot", AutoStartPos.START_POS_DEPOT, false, true);

            moveToChoiceMenu.addChoice("None", MoveTo.NONE, true, false);
            moveToChoiceMenu.addChoice("Outpost Side", MoveTo.OUTPOST);
            moveToChoiceMenu.addChoice("Depot Side", MoveTo.DEPOT, false, true);

            passBackChoiceMenu.addChoice("None", PassBack.NONE, true, false);
            passBackChoiceMenu.addChoice("Hoard", PassBack.HOARD);
            passBackChoiceMenu.addChoice("Pass Back", PassBack.PASS_BACK, false, true);

            climbSideChoiceMenu.addChoice("Depot Side", TaskAutoClimb.ClimbSide.DEPOT, true, false);
            climbSideChoiceMenu.addChoice("Outpost Side", TaskAutoClimb.ClimbSide.OUTPOST, false, true);

            typeChoiceMenu.addChoice("Trench Auto", Type.TRENCH, true, false);
            typeChoiceMenu.addChoice("Bump Auto", Type.BUMP, false, false);
            typeChoiceMenu.addChoice("Center Auto", Type.CENTER, false, true);

            sweepDistanceChoiceMenu.addChoice("Standard", SweepDistance.STANDARD, false, true);
            sweepDistanceChoiceMenu.addChoice("Shallow Sweep", SweepDistance.SHALLOW_SWEEP, false, false);
            sweepDistanceChoiceMenu.addChoice("Push Fuel", SweepDistance.PUSH_FUEL, true, false);
            //
            // Initialize dashboard with default choice values.
            //
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_START_DELAY, 0.0);

            dashboard.refreshKey(Dashboard.DBKEY_AUTO_DEPOT_PICKUP, false);
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_OUTPOST_PICKUP, false);
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_NEUTRAL_ZONE_PICKUP, true);
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_CLIMB, false);
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_NEUTRAL_ZONE_CYCLES, 0.0);

            dashboard.refreshKey(Dashboard.DBKEY_AUTO_PATHFILE, "DrivePath.csv");
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_X_DRIVE_DISTANCE, 0.0);      // in feet
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_Y_DRIVE_DISTANCE, 0.0);      // in feet
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_TURN_ANGLE, 0.0);            // in degrees
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_DRIVE_TIME, 0.0);            // in seconds
            dashboard.refreshKey(Dashboard.DBKEY_AUTO_DRIVE_POWER, 0.0);
        }   //AutoChoices

        //
        // Getters for autonomous mode choices.
        //

        // public DriverStation.Alliance getAlliance()
        // {
        //     // Get alliance info from FMS if one is connected. If not, get it from dashboard.
        //     FrcMatchInfo matchInfo = FrcMatchInfo.getMatchInfo();
        //     return matchInfo.eventName != null? matchInfo.alliance: allianceMenu.getCurrentChoiceObject();
        // }   //getAlliance

        // public AutoStrategy getStrategy()
        // {
        //     return autoStrategyMenu.getCurrentChoiceObject();
        // }   //getStrategy

        // public AutoStartPos getStartPos()
        // {
        //     return autoStartPosMenu.getCurrentChoiceObject();
        // }   //getStartPos

        // public double getStartDelay()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_START_DELAY, 0.0);
        // }   //getStartDelay

        // public boolean depotPickup()
        // {
        //     return dashboard.getBoolean(Dashboard.DBKEY_AUTO_DEPOT_PICKUP, false);
        // }   //depotPickup

        // public boolean outpostPickup()
        // {
        //     return dashboard.getBoolean(Dashboard.DBKEY_AUTO_OUTPOST_PICKUP, false);
        // }   //outpostPickup

        // public boolean neutralZonePickup()
        // {
        //     return dashboard.getBoolean(Dashboard.DBKEY_AUTO_NEUTRAL_ZONE_PICKUP, true);
        // }   //neutralZonePickup

        // public MoveTo getMoveTo()
        // {
        //     return moveToChoiceMenu.getCurrentChoiceObject();
        // }   //getMoveTo

        // public PassBack getPassBack()
        // {
        //     return passBackChoiceMenu.getCurrentChoiceObject();
        // }   //getPassBack

        // public boolean getClimb()
        // {
        //     return dashboard.getBoolean(Dashboard.DBKEY_AUTO_CLIMB, false);
        // }   //getClimb

        // public TaskAutoClimb.ClimbSide getClimbSide()
        // {
        //     return climbSideChoiceMenu.getCurrentChoiceObject();
        // }   //getClimbSide

        // public double getNeutralZoneCycles()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_NEUTRAL_ZONE_CYCLES, 0.0);
        // }   //getNeutralZoneCycles

        // public Type getType()
        // {
        //     return typeChoiceMenu.getCurrentChoiceObject();
        // }   //getType

        // public SweepDistance getSweepDistance()
        // {
        //     return sweepDistanceChoiceMenu.getCurrentChoiceObject();
        // }   //getSweepDistance

        // public String getPathFile()
        // {
        //     return dashboard.getString(Dashboard.DBKEY_AUTO_PATHFILE, "DrivePath.csv");
        // }   //getPathFile

        // public double getXDriveDistance()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_X_DRIVE_DISTANCE, 0.0);
        // }   //getXDriveDistance

        // public double getYDriveDistance()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_Y_DRIVE_DISTANCE, 0.0);
        // }   //getYDriveDistance

        // public double getTurnAngle()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_TURN_ANGLE, 0.0);
        // }   //getTurnAngle

        // public double getDriveTime()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_DRIVE_TIME, 0.0);
        // }   //getDriveTime

        // public double getDrivePower()
        // {
        //     return dashboard.getNumber(Dashboard.DBKEY_AUTO_DRIVE_POWER, 0.0);
        // }   //getDrivePower

        public void fetchChoices()
        {
            // Get alliance info from FMS if one is connected. If not, get it from dashboard.
            FrcMatchInfo matchInfo = FrcMatchInfo.getMatchInfo();
            alliance = DriverStation.isFMSAttached() && matchInfo.alliance != null?
                matchInfo.alliance: allianceMenu.getCurrentChoiceObject();
            strategy = autoStrategyMenu.getCurrentChoiceObject();
            startPos = autoStartPosMenu.getCurrentChoiceObject();
            startDelay = dashboard.getNumber(Dashboard.DBKEY_AUTO_START_DELAY, 0.0);
            depotPickup = dashboard.getBoolean(Dashboard.DBKEY_AUTO_DEPOT_PICKUP, false);
            outpostPickup = dashboard.getBoolean(Dashboard.DBKEY_AUTO_OUTPOST_PICKUP, false);
            neutralZonePickup = dashboard.getBoolean(Dashboard.DBKEY_AUTO_NEUTRAL_ZONE_PICKUP, true);
            moveTo = moveToChoiceMenu.getCurrentChoiceObject();
            passback = passBackChoiceMenu.getCurrentChoiceObject();
            doClimb = dashboard.getBoolean(Dashboard.DBKEY_AUTO_CLIMB, false);
            climbSide = climbSideChoiceMenu.getCurrentChoiceObject();
            neutralZoneCycles = dashboard.getNumber(Dashboard.DBKEY_AUTO_NEUTRAL_ZONE_CYCLES, 0.0);
            autoType = typeChoiceMenu.getCurrentChoiceObject();
            sweepDistance = sweepDistanceChoiceMenu.getCurrentChoiceObject();

            pathFile = dashboard.getString(Dashboard.DBKEY_AUTO_PATHFILE, "DrivePath.csv");
            xDriveDistance = dashboard.getNumber(Dashboard.DBKEY_AUTO_X_DRIVE_DISTANCE, 0.0);
            yDriveDistance = dashboard.getNumber(Dashboard.DBKEY_AUTO_Y_DRIVE_DISTANCE, 0.0);
            turnAngle = dashboard.getNumber(Dashboard.DBKEY_AUTO_TURN_ANGLE, 0.0);
            driveTime = dashboard.getNumber(Dashboard.DBKEY_AUTO_DRIVE_TIME, 0.0);
            drivePower = dashboard.getNumber(Dashboard.DBKEY_AUTO_DRIVE_POWER, 0.0);
        }   //fetchChoices

        @Override
        public String toString()
        {
            return "alliance=\"" + alliance + "\" " +
                   "strategy=\"" + strategy + "\" " +
                   "startPos=\"" + startPos + "\" " +
                   "startDelay=" + startDelay + " sec " +

                   "depotPickup=\"" + depotPickup + "\" " +
                   "outpostPickup=\"" + outpostPickup + "\" " +
                   "neutralZonePickup=\"" + neutralZonePickup + "\" " +
                   "moveTo=\"" + moveTo + "\" " +
                   "passBack=\"" + passback + "\" " +
                   "climb=\"" + doClimb + "\" " +
                   "climbSide=\"" + climbSide + "\" " +
                   "neutralZoneCycles=\"" + neutralZoneCycles + "\" " +
                   "autoType=\"" + autoType + "\" " +
                   "sweepDistance=\"" + sweepDistance + "\" " +

                   "pathFile=\"" + pathFile + "\" " +
                   "xDistance=" + xDriveDistance + " ft " +
                   "yDistance=" + yDriveDistance + " ft " +
                   "turnDegrees=" + turnAngle + " deg " +
                   "driveTime=" + driveTime + " sec " +
                   "drivePower=" + drivePower + "\" ";
        }   //toString

    }   //class AutoChoices

    //
    // Global objects.
    //

    public static final AutoChoices autoChoices = new AutoChoices();
    private final Robot robot;
    private final TrcCommand rebuiltAuto;
    private final TrcCommand dcmpAuto;
    private final TrcCommand disruptAuto;
    private TrcCommand autoCommand;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object to access all robot hardware and subsystems.
     */
    public FrcAuto(Robot robot)
    {
        //
        // Create and initialize global objects.
        //
        this.robot = robot;
        rebuiltAuto = new CmdRebuiltAuto(robot, autoChoices);
        dcmpAuto = new CmdDcmpAuto(robot, autoChoices);
        disruptAuto = new CmdDisruptAuto(robot, autoChoices);
    }   //FrcAuto

    /**
     * This method checks if an autonomous command is running.
     *
     * @return true if autonomous command is running, false otherwise.
     */
    public boolean isAutoActive()
    {
        return autoCommand != null && autoCommand.isActive();
    }   //isAutoActive

    /**
     * This method cancels the autonomous command if one is running.
     */

    //
    // Implements TrcRobot.RunMode.
    //

    /**
     * This method is called when the autonomous mode is about to start. Typically, you put code that will prepare
     * the robot for start of autonomous here such as creating autonomous command according to the chosen autonomous
     * strategy, initializing autonomous command and enabling/configuring sensors and subsystems that are necessary
     * for the autonomous command.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(RunMode prevMode, RunMode nextMode)
    {
        //
        // Create autonomous command.
        //
        switch (autoChoices.strategy)
        {
            case REBUILT_AUTO:
                if (robot.robotBase != null)
                {
                    autoCommand = rebuiltAuto;
                }
                break;
            
            case DCMP_AUTO:
                if (robot.robotBase != null)
                {
                    autoCommand = dcmpAuto;
                }
                break;
            
            case DISRUPT_AUTO:
                if (robot.robotBase != null)
                {
                    autoCommand = disruptAuto;
                }
                break;

            case PP_DRIVE:
                if (robot.robotBase != null)
                {
                    autoCommand = new CmdPurePursuitDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase,
                        robot.robotInfo.baseParams.xDrivePidCoeffs, robot.robotInfo.baseParams.yDrivePidCoeffs,
                        robot.robotInfo.baseParams.turnPidCoeffs, robot.robotInfo.baseParams.pathVelPidCoeffs);
                    try
                    {
                        ((CmdPurePursuitDrive) autoCommand).setPath(
                            0.0, false,
                            robot.robotInfo.baseParams.profiledMaxDriveVelocity,
                            robot.robotInfo.baseParams.profiledMaxDriveAcceleration,
                            robot.robotInfo.baseParams.profiledMaxDriveDeceleration, null, null,
                            RobotParams.Robot.teamFolderPath + "/" + autoChoices.pathFile, false);
                    }
                    catch (RuntimeException e)
                    {
                        // The path file is missing or bad: don't move.
                        robot.globalTracer.traceErr(
                            moduleName, "Can't read the path file %s: %s", autoChoices.pathFile, e.getMessage());
                        autoCommand = null;
                    }
                }
                break;

            case PID_DRIVE:
                if (robot.robotBase != null)
                {
                    autoCommand = new CmdPidDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase, robot.robotBase.pidDrive);
                    // X is forward, Y is left (the Dashboard X/Y drive distances follow the robot frame).
                    ((CmdPidDrive) autoCommand).setPath(
                        autoChoices.startDelay, autoChoices.drivePower, null, null,
                        new TrcPose2D(autoChoices.xDriveDistance*12.0,
                                      autoChoices.yDriveDistance*12.0,
                                      autoChoices.turnAngle));
                }
                break;

            case TIMED_DRIVE:
                if (robot.robotBase != null)
                {
                    // Drive forward (X) for the drive time.
                    autoCommand = new CmdTimedDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase, autoChoices.startDelay,
                        autoChoices.driveTime, autoChoices.drivePower, 0.0, 0.0);
                }
                break;

            case HYBRID_MODE_AUTO:
            case DO_NOTHING:
            default:
                autoCommand = null;
                robot.globalTracer.traceInfo(moduleName, "MatchInfo: " + FrcMatchInfo.getMatchInfo());
                robot.globalTracer.traceInfo(moduleName, "AutoChoices: " + autoChoices);
                break;
        }

        if (autoCommand != null)
        {
            autoCommand.start();
        }
    }   //startMode

    /**
     * This method is called when autonomous mode is about to end. Typically, you put code that will do clean
     * up here such as canceling unfinished autonomous command and disabling autonomous sensors and subsystems.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void stopMode(RunMode prevMode, RunMode nextMode)
    {
        //
        // Stop autonomous command.
        //
        if (autoCommand != null)
        {
            autoCommand.cancel();
        }
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update For example, TeleOp joystick code or status display code can be put here since
     * human responses are considered slow.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        // The autonomous command runs itself (TrcCommand) once started.
    }   //periodic

}   //class FrcAuto
