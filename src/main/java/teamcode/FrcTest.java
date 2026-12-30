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

import org.wpilib.command2.CommandScheduler;

import java.util.Locale;

import frclib.driverio.FrcChoiceMenu;
import frclib.driverio.FrcDashboard;
import teamcode.gamepadprofiles.TestModeProfile;
import trclib.command.CmdDriveMotorsTest;
import trclib.command.CmdPidDrive;
import trclib.command.CmdTimedDrive;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcRobot.RunMode;
import trclib.subsystem.TrcDriveSubsystem;
import trclib.subsystem.TrcSubsystem;
import trclib.subsystem.TrcSubsystem.TuneAction;
import trclib.timer.TrcTimer;

/**
 * This class implements the code to run in Test Mode.
 */
public class FrcTest extends FrcTeleOp
{
    private static final String moduleName = FrcTest.class.getSimpleName();
    //
    // Global constants.
    //

    //
    // Tests.
    //
    private enum Test
    {
        SUBSYSTEMS_TEST,
        DRIVE_SPEED_TEST,
        DRIVE_MOTORS_TEST,
        X_TIMED_DRIVE,
        Y_TIMED_DRIVE,
        PP_DRIVE,
        PID_DRIVE,
        TUNE_SUBSYSTEM,
        TUNE_SHOOT_TABLE,
        VISION_TEST
    }   //enum Test

    /**
     * This class encapsulates all user choices for test mode from the smart dashboard.
     *
     * To add a test choice, follow the steps below:
     * 1. Add a DBKEY string constant.
     * 2. If the choice is a choice menu, create a FrcChoiceMenu variable for it, create the enum type if necessary,
     *    add code to create the FrcChoiceMenu object and add choices to it.
     * 3. Publish the new choice to the Dashboard (refreshKey) with its default value if necessary.
     * 4. Add a getter method for the new choice.
     * 5. Add an entry of the new choice to the toString method.
     */
    public static class TestChoices
    {
        private final FrcDashboard dashboard = FrcDashboard.getInstance();
        private final FrcChoiceMenu<Test> testMenu;

        public TestChoices()
        {
            //
            // Create test mode specific choice menus.
            //
            testMenu = new FrcChoiceMenu<>(Dashboard.DBKEY_TEST_TESTS);
            //
            // Populate test mode menus.
            //
            testMenu.addChoice("Subsystems Test", Test.SUBSYSTEMS_TEST, true, false);
            testMenu.addChoice("Drive Speed Test", Test.DRIVE_SPEED_TEST);
            testMenu.addChoice("Drive Motors Test", Test.DRIVE_MOTORS_TEST);
            testMenu.addChoice("X Timed Drive", Test.X_TIMED_DRIVE);
            testMenu.addChoice("Y Timed Drive", Test.Y_TIMED_DRIVE);
            testMenu.addChoice("PurePursuit Drive", Test.PP_DRIVE);
            testMenu.addChoice("PID Drive", Test.PID_DRIVE);
            testMenu.addChoice("Tune Subsystem", Test.TUNE_SUBSYSTEM);
            testMenu.addChoice("Tune Shoot Table", Test.TUNE_SHOOT_TABLE);
            testMenu.addChoice("Vision Test", Test.VISION_TEST, false, true);
            //
            // Initialize dashboard with default choice values.
            //
            dashboard.refreshKey(Dashboard.DBKEY_TEST_X_TARGET, 0.0);    // in ft
            dashboard.refreshKey(Dashboard.DBKEY_TEST_Y_TARGET, 0.0);    // in ft
            dashboard.refreshKey(Dashboard.DBKEY_TEST_TURN_TARGET, 0.0); // in degrees
            dashboard.refreshKey(Dashboard.DBKEY_TEST_DRIVE_POWER, 0.5);
            dashboard.refreshKey(Dashboard.DBKEY_TEST_TURN_POWER, 0.5);
            dashboard.refreshKey(Dashboard.DBKEY_TEST_DRIVE_TIME, 0.0);  // in seconds

            dashboard.refreshKey(
                Dashboard.DBKEY_TEST_SUBSYSTEM_NAME,
                RobotParams.Preferences.testSubsystemName != null? RobotParams.Preferences.testSubsystemName: "");
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KP, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KI, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KD, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KF, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_IZONE, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_TOLERANCE, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_SOFTWARE_PID, false);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_TARGET, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KS, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KV, 0.0);
            dashboard.refreshKey(TrcSubsystem.DBKEY_TUNE_KA, 0.0);
            dashboard.refreshKey(TrcDriveSubsystem.DBKEY_TEST_AREA_LENGTH, 0.0);
            dashboard.refreshKey(TrcDriveSubsystem.DBKEY_TEST_AREA_WIDTH, 0.0);
            dashboard.refreshKey(
                TrcDriveSubsystem.DBKEY_MIN_BATTERY_VOLTAGE, TrcDriveSubsystem.DEF_MIN_BATTERY_VOLTAGE);
        }   //TestChoices

        //
        // Getters for test mode choices.
        //

        public Test getTest()
        {
            return testMenu.getCurrentChoiceObject();            
        }   //getTest

        public double getXTarget()
        {
            return dashboard.getNumber(Dashboard.DBKEY_TEST_X_TARGET, 0.0);
        }   //getXTarget

        public double getYTarget()
        {
            return dashboard.getNumber(Dashboard.DBKEY_TEST_Y_TARGET, 0.0);
        }   //getYTarget

        public double getTurnTarget()
        {
            return dashboard.getNumber(Dashboard.DBKEY_TEST_TURN_TARGET, 0.0);
        }   //getTurnTarget

        public double getDrivePower()
        {
            return dashboard.getNumber(Dashboard.DBKEY_TEST_DRIVE_POWER, 0.5);
        }   //getDrivePower

        public double getTurnPower()
        {
            return dashboard.getNumber(Dashboard.DBKEY_TEST_TURN_POWER, 0.5);
        }   //getTurnPower

        public double getDriveTime()
        {
            return dashboard.getNumber(Dashboard.DBKEY_TEST_DRIVE_TIME, 0.0);
        }   //getDriveTime

        public String getSubsystemName()
        {
            return dashboard.getString(
                Dashboard.DBKEY_TEST_SUBSYSTEM_NAME,
                RobotParams.Preferences.testSubsystemName != null? RobotParams.Preferences.testSubsystemName: "");
        }   //getSubsystemName

        @Override
        public String toString()
        {
            return String.format(
                Locale.US,
                "Test=\"%s\" " +
                "xTarget=\"%.1f ft\" " +
                "yTarget=\"%.1f ft\" " +
                "turnTarget=\"%.0f deg\" " +
                "drivePower=\"%.1f\" " +
                "turnPower=\"%.1f\" " +
                "driveTime=\"%.0f sec\" " +
                "subsystemName=\"%s\" ",
                getTest(), getXTarget(), getYTarget(), getTurnTarget(), getDrivePower(), getTurnPower(),
                getDriveTime(), getSubsystemName());
        }   //toString

    }   //class TestChoices

    //
    // Global objects.
    //
    public static final TestChoices testChoices = new TestChoices();
    // The test that was selected when the mode started.
    private Test test = null;
    private TrcCommand testCommand = null;
    // Drive Speed Test.
    private double maxDriveVelocity = 0.0;
    private double maxDriveAcceleration = 0.0;
    private double maxDriveDeceleration = 0.0;
    private double maxTurnVelocity = 0.0;
    private double prevTime = 0.0;
    private double prevVelocity = 0.0;

    public FrcTest(Robot robot)
    {
        //
        // Call TeleOp constructor.
        //
        super(robot);
        // FrcTeleOp has created the profiles of the people.
        new TestModeProfile(robot, this);
    }   //FrcTest

    /**
     * This method selects the gamepad profiles for the selected test.
     */
    @Override
    protected void selectGamepadProfiles()
    {
        String driverSuffix = "", operatorSuffix = "";

        switch (test)
        {
            case SUBSYSTEMS_TEST:
            case DRIVE_SPEED_TEST:
            case VISION_TEST:
                break;

            case TUNE_SUBSYSTEM:
                driverSuffix = TestModeProfile.TUNE_SUBSYSTEM;
                operatorSuffix = TestModeProfile.TUNE_SUBSYSTEM;
                break;

            case TUNE_SHOOT_TABLE:
                operatorSuffix = TestModeProfile.TUNE_SHOOT_TABLE;
                break;

            default:
                driverSuffix = TestModeProfile.NO_STICKS;
                operatorSuffix = TestModeProfile.NO_STICKS;
                break;
        }

        robot.profileSelector.selectProfiles(
            robot.profileSelector.getDriverId() + driverSuffix,
            robot.profileSelector.getOperatorId() + operatorSuffix);
    }   //selectGamepadProfiles

    //
    // Overriding TrcRobot.RobotMode.
    //

    @Override
    public void startMode(RunMode prevMode, RunMode nextMode)
    {
        if (RobotParams.Preferences.hybridMode)
        {
            // Cancels all running commands at the start of test mode.
            CommandScheduler.getInstance().cancelAll();
        }
        // Changing the test on the dashboard takes effect the next time Test mode starts.
        test = testChoices.getTest();
        //
        // Call TeleOp startMode.
        //
        super.startMode(prevMode, nextMode);
        //
        // Retrieve Test choices.
        //
        robot.globalTracer.traceInfo(moduleName, "TestChoices: " + testChoices);
        //
        // Create Command objects according to test choice.
        //
        switch (test)
        {
            case DRIVE_MOTORS_TEST:
                if (robot.robotBase != null)
                {
                    testCommand = new CmdDriveMotorsTest(
                        moduleName + ".testCommand", robot.robotBase.driveBase, robot.robotBase.driveMotors, 5.0, 0.5);
                }
                break;

            case X_TIMED_DRIVE:
                // X is forward.
                if (robot.robotBase != null)
                {
                    robot.robotBase.driveBase.resetOdometry();
                    // robot.robotDrive.driveBase.setGyroAssistEnabled(robot.robotDrive.pidDrive.getTurnPidCtrl());
                    testCommand = new CmdTimedDrive(
                        moduleName + ".testCommand", robot.robotBase.driveBase, 0.0, testChoices.getDriveTime(),
                        testChoices.getDrivePower(), 0.0, 0.0);
                }
                break;

            case Y_TIMED_DRIVE:
                // Y is left, holonomic drive bases only.
                if (robot.robotBase != null && robot.robotBase.driveBase.supportsHolonomicDrive())
                {
                    robot.robotBase.driveBase.resetOdometry();
                    // robot.robotDrive.driveBase.setGyroAssistEnabled(robot.robotDrive.pidDrive.getTurnPidCtrl());
                    testCommand = new CmdTimedDrive(
                        moduleName + ".testCommand", robot.robotBase.driveBase, 0.0, testChoices.getDriveTime(),
                        0.0, testChoices.getDrivePower(), 0.0);
                }
                break;

            case PP_DRIVE:
                if (robot.robotBase != null && robot.robotBase.purePursuitDrive != null)
                {
                    robot.robotBase.driveBase.resetOdometry();
                    robot.robotBase.purePursuitDrive.setMoveOutputLimit(testChoices.getDrivePower());
                    robot.robotBase.purePursuitDrive.setRotOutputLimit(testChoices.getTurnPower());
                    robot.robotBase.purePursuitDrive.start(
                        true,
                        null,
                        new TrcPose2d(
                            testChoices.getXTarget()*12.0, testChoices.getYTarget()*12.0,
                            testChoices.getTurnTarget()));
                }
                break;

            case PID_DRIVE:
                if (robot.robotBase != null && robot.robotBase.pidDrive != null)
                {
                    robot.robotBase.driveBase.resetOdometry();
                    // Turn exactly as asked, even if it is more than 180 degrees.
                    robot.robotBase.pidDrive.setWarpSpaceEnabled(false);
                    testCommand = new CmdPidDrive(
                        moduleName + ".testCommand", robot.robotBase.driveBase, robot.robotBase.pidDrive);
                    ((CmdPidDrive) testCommand).setPath(
                        0.0, testChoices.getDrivePower(), null, null,
                        new TrcPose2d(
                            testChoices.getXTarget()*12.0, testChoices.getYTarget()*12.0,
                            testChoices.getTurnTarget()));
                }
                break;

            default:
                break;
        }

        //
        // Start test command if necessary.
        //
        if (testCommand != null)
        {
            testCommand.start();
        }
    }   //startMode

    @Override
    public void stopMode(RunMode prevMode, RunMode nextMode)
    {
        switch (test)
        {
            case X_TIMED_DRIVE:
            case Y_TIMED_DRIVE:
                // Cancel GyroAssist in case we turned it on for timed drive.
                if (robot.robotBase != null)
                {
                    robot.robotBase.driveBase.setGyroAssistEnabled(null);
                }
                break;

            default:
                break;
        }

        if (testCommand != null)
        {
            testCommand.cancel();
            // The next test may not have a command, it must not start this one again.
            testCommand = null;
        }

        if (robot.robotBase != null && robot.robotBase.pidDrive != null)
        {
            // The PID drive test turned it off.
            robot.robotBase.pidDrive.setWarpSpaceEnabled(true);
        }

        super.stopMode(prevMode, nextMode);
    }   //stopMode

    //
    // Must override TeleOp so it doesn't fight with us.
    //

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
        int lineNum = 1;

        //
        // Run test Cmd.
        //
        switch (test)
        {
            case TUNE_SUBSYSTEM:
                TrcSubsystem.updateTuneGraph();
                break;

            case DRIVE_SPEED_TEST:
                if (robot.robotBase != null)
                {
                    double currTime = TrcTimer.getCurrentTime();
                    TrcPose2d velPose = robot.robotBase.driveBase.getRobotVelocity();
                    double velocity = TrcUtil.magnitude(velPose.x, velPose.y);
                    double acceleration = 0.0;
                    double deceleration = 0.0;
                    double deltaTime = currTime - prevTime;

                    if (prevTime != 0.0)
                    {
                        if (velocity > prevVelocity)
                        {
                            acceleration = (velocity - prevVelocity)/deltaTime;
                        }
                        else
                        {
                            deceleration = (prevVelocity - velocity)/deltaTime;
                        }
                    }

                    if (velocity > maxDriveVelocity)
                    {
                        maxDriveVelocity = velocity;
                    }

                    if (acceleration > maxDriveAcceleration)
                    {
                        maxDriveAcceleration = acceleration;
                    }

                    if (deceleration > maxDriveDeceleration)
                    {
                        maxDriveDeceleration = deceleration;
                    }

                    if (velPose.angle > maxTurnVelocity)
                    {
                        maxTurnVelocity = velPose.angle;
                    }

                    prevTime = currTime;
                    prevVelocity = velocity;

                    robot.dashboard.displayPrintf(lineNum++, "Drive Vel: (%.1f/%.1f)", velocity, maxDriveVelocity);
                    robot.dashboard.displayPrintf(
                        lineNum++, "Drive Accel: (%.1f/%.1f)", acceleration, maxDriveAcceleration);
                    robot.dashboard.displayPrintf(
                        lineNum++, "Drive Decel: (%.1f/%.1f)", deceleration, maxDriveDeceleration);
                    robot.dashboard.displayPrintf(
                        lineNum++, "Turn Vel: (%.1f/%.1f)", velPose.angle, maxTurnVelocity);
                }
                break;

            default:
                break;
        }

        if (slowPeriodicLoop)
        {
            switch (test)
            {
                case TUNE_SUBSYSTEM:
                    lineNum = robot.robotDriveBase.displayTuneStatus(lineNum);
                    break;

                case X_TIMED_DRIVE:
                case Y_TIMED_DRIVE:
                    if (robot.robotBase != null)
                    {
                        double flEnc = Math.abs(
                            robot.robotBase.driveMotors[MotorIndex.FrontLeft.value].getMotorPosition());
                        double frEnc = Math.abs(
                            robot.robotBase.driveMotors[MotorIndex.FrontRight.value].getMotorPosition());
                        double blEnc = Math.abs(
                            robot.robotBase.driveMotors[MotorIndex.BackLeft.value] != null?
                                robot.robotBase.driveMotors[MotorIndex.BackLeft.value].getMotorPosition(): 0.0);
                        double brEnc = Math.abs(
                            robot.robotBase.driveMotors[MotorIndex.BackRight.value] != null?
                                robot.robotBase.driveMotors[MotorIndex.BackRight.value].getMotorPosition(): 0.0);
                        robot.dashboard.displayPrintf(lineNum++, "Enc:fl=%f,fr=%f", flEnc, frEnc);
                        robot.dashboard.displayPrintf(lineNum++, "Enc:bl=%f,br=%f", blEnc, brEnc);
                        robot.dashboard.displayPrintf(lineNum++, "EncAverage=%f", (flEnc + frEnc + blEnc + brEnc) / 4.0);
                        robot.dashboard.displayPrintf(
                            lineNum++, "RobotPose=%s", robot.robotBase.driveBase.getFieldPosition());
                    }
                    break;

                case PP_DRIVE:
                case PID_DRIVE:
                    if (robot.robotBase != null)
                    {
                        TrcPidController xPidCtrl = null, yPidCtrl = null, turnPidCtrl = null;

                        if (robot.robotBase.purePursuitDrive != null)
                        {
                            xPidCtrl = robot.robotBase.purePursuitDrive.getXPosPidCtrl();
                            yPidCtrl = robot.robotBase.purePursuitDrive.getYPosPidCtrl();
                            turnPidCtrl = robot.robotBase.purePursuitDrive.getTurnPidCtrl();
                        }
                        else if (test == Test.PID_DRIVE && robot.robotBase.pidDrive != null)
                        {
                            xPidCtrl = robot.robotBase.pidDrive.getXPidCtrl();
                            yPidCtrl = robot.robotBase.pidDrive.getYPidCtrl();
                            turnPidCtrl = robot.robotBase.pidDrive.getTurnPidCtrl();
                        }

                        robot.dashboard.displayPrintf(
                            lineNum++, "RobotPose=%s", robot.robotBase.driveBase.getFieldPosition());
                        if (xPidCtrl != null)
                        {
                            xPidCtrl.displayPidInfo(lineNum);
                            lineNum += 2;
                        }
                        if (yPidCtrl != null)
                        {
                            yPidCtrl.displayPidInfo(lineNum);
                            lineNum += 2;
                        }
                        if (turnPidCtrl != null)
                        {
                            turnPidCtrl.displayPidInfo(lineNum);
                            lineNum += 2;
                        }
                    }
                    break;

                case TUNE_SHOOT_TABLE:
                    if (robot.vision != null)
                    {
                        TrcPose2d targetPose = robot.getShooterToTargetPose();
                        if (targetPose != null)
                        {
                            robot.dashboard.putNumber(
                                Dashboard.DBKEY_SHOOTER_DISTANCE_TO_TARGET, Math.hypot(targetPose.x, targetPose.y));
                        }
                    }
                    break;

                case VISION_TEST:
                    lineNum = doVisionTest(lineNum);
                    break;

                default:
                    break;
            }
        }
    }   //periodic

    //
    // Gamepad handlers of the tests.
    //

    /**
     * This method moves or stops the tune item named on the dashboard. Moving it first applies the tune parameters on
     * the dashboard.
     *
     * @param action specifies what to do with it.
     */
    public void tuneSubsystem(TuneAction action)
    {
        // Stop the item that was moved, not the one on the dashboard: the name may have been changed since.
        String tuneItemName =
            action == TuneAction.Stop? TrcSubsystem.getTuneItemName(): testChoices.getSubsystemName();

        robot.globalTracer.traceInfo(moduleName, ">>>>> Tune %s: %s", tuneItemName, action);
        TrcSubsystem.performTuneAction(action, tuneItemName);
    }   //tuneSubsystem

    /**
     * This method shows the parameters of the subsystem that is being tuned on the dashboard.
     */
    public void loadTuneParams()
    {
        robot.globalTracer.traceInfo(moduleName, ">>>>> Load tune parameters of subsystem in test.");
        TrcSubsystem.loadTuneParams(testChoices.getSubsystemName());
    }   //loadTuneParams

    /**
     * This method sets the flywheel velocity and the tilt angle of both shooters to the ones on the dashboard, for
     * tuning the shoot table.
     */
    public void aimShooters()
    {
        if (robot.leftShooter != null)
        {
            robot.leftShooter.setShootMotorRPM(
                robot.dashboard.getNumber(Dashboard.DBKEY_TEST_LSHOOTER_TARGET_RPM, 0.0),
                null);
            robot.leftShooter.setTiltAngle(
                robot.dashboard.getNumber(Dashboard.DBKEY_TEST_LTILT_TARGET_POS, 0.0));
        }

        if (robot.rightShooter != null)
        {
            robot.rightShooter.setShootMotorRPM(
                robot.dashboard.getNumber(Dashboard.DBKEY_TEST_RSHOOTER_TARGET_RPM, 0.0),
                null);
            robot.rightShooter.setTiltAngle(
                robot.dashboard.getNumber(Dashboard.DBKEY_TEST_RTILT_TARGET_POS, 0.0));
        }
    }   //aimShooters

    //
    // Implement tests.
    //

    /**
     * This method calls vision code to detect target objects and display their info.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     */
    private int doVisionTest(int lineNum)
    {
        if (robot.vision != null)
        {
            lineNum = robot.vision.updateStatus(lineNum, true);
        }

        return lineNum;
    }   //doVisionTest

}   //class FrcTest
