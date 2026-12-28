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
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHEPIXYRWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.system.Filesystem;

import frclib.robotcore.FrcField;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.DriveBase.RobotType;
import teamcode.subsystems.Shooter;
import trclib.dataprocessor.TrcLookupTable.Interpolation;
import trclib.drivebase.TrcDriveBase;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class contains robot and subsystem constants and parameters.
 */
public class RobotParams
{
    /**
     * This class contains robot preferences. It enables/disables various robot features. This is especially useful
     * during robot development where some subsystems may not be available or ready yet. By disabling unavailable
     * subsystems, one can test the rest of the robot without the fear of code crashing when some subsystems are not
     * found.
     */
    public static class Preferences
    {
        // Global config
        public static final RobotType robotType                 = RobotType.RebuiltRobot;
        public static final boolean inCompetition               = false;
        public static final boolean hybridMode                  = false;
        public static final boolean useTraceLog                 = true;
        // Data log: the subsystem data of each mode in a wpilog file next to the trace log, for AdvantageScope.
        public static final boolean useDataLog                  = true;
        public static final boolean useCommStatusMonitor        = false;
        // Sensors and Indicators
        public static final boolean usePdp                      = false;
        public static final boolean usePressureSensor           = false;
        // Driver feedback
        // Status Update: Dashboard Update may affect robot loop time, don't do it when in competition.
        public static final boolean updateDashboard             = !inCompetition;   // Start up default value.
        public static final boolean useLED                      = true;
        public static final boolean useRumble                   = true;
        public static final boolean hasDriverGameController     = true;
        public static final boolean hasOperatorGameController   = robotType == RobotType.RebuiltRobot;
        // Vision
        public static final boolean useVision                   = true;
        public static final boolean showVisionStatus            = !inCompetition;
        public static final boolean usePhotonVision             = true;
        public static final boolean useOpenCvVision             = false;
        public static final boolean useWebcamAprilTagVision     = false;
        public static final boolean useWebcamColorBlobVision    = false;
        public static final boolean useSolvePnp                 = false;
        public static final boolean useStreamCamera             = false;
        public static final boolean visionRelocalizeEnabled     = true;
        public static final boolean useWpiLibPoseEstimator      = true;
        // Master switches for Subsystems
        public static final boolean useSubsystems               = robotType == RobotType.RebuiltRobot;
        public static final boolean showSubsystemStatus         = true;
        public static final boolean zeroCalSubsystems           = true;
        public static final String testSubsystemName            = Shooter.Params.TURRET_MOTOR_NAME;
        // Drive Base Subsystem
        public static final boolean useDriveBase                = true;
        public static final boolean showDriveBaseStatus         = !inCompetition;
        public static final boolean debugDriveBase              = false;
        public static final boolean debugPidDrive               = false;
        public static final boolean showDrivePower              = false;
        public static final boolean useGyroAssist               = false;
        public static final boolean useAntiTipping              = false;
        // Other Subsystems
        public static final boolean useLeftShooter              = true;
        public static final boolean useRightShooter             = true;
        public static final boolean showShooterStatus           = true;
        public static final Interpolation shooterInterpolation  = Interpolation.PolynomialRegression;
        public static final boolean useMotionCompensation       = true;
        public static final boolean useIntake                   = true;
        public static final boolean showIntakeStatus            = true;
        public static final boolean useClimber                  = true;
        public static final boolean showClimberStatus           = true;
        // Auto Tasks
        public static final boolean useAutoShootTask            = true;
        public static final boolean useAutoPickupTask           = false;
        public static final boolean useAutoClimbTask            = true;
    }   //class Preferences

    /**
     * This class contains the Robot Hardware Configurations.
     */
    public static class HwConfig
    {
        // Joystick ports.
        public static final int XBOX_DRIVER_CONTROLLER          = 0;
        public static final int XBOX_OPERATOR_CONTROLLER        = 1;
        // CAN Bus Names
        // CAN bus of the devices created without a CAN bus name. It must be a SystemCore CAN port (can_s0 to can_s4).
        public static final String CANBUS_DEFAULT               = "can_s0";
        public static final String CANBUS_CANIVORE              = "2026_CANivore";
        // CAN IDs.
        public static final int CANID_PDP                       = 1;
        public static final int CANID_PCM                       = 2;
        public static final int CANID_PIGEON2                   = 10;
        // Drive Motor CAN IDs.
        public static final int CANID_FLDRIVE_MOTOR             = 3;    //Orange
        public static final int CANID_FRDRIVE_MOTOR             = 4;    //Yellow
        public static final int CANID_BLDRIVE_MOTOR             = 5;    //Green
        public static final int CANID_BRDRIVE_MOTOR             = 6;    //Blue
        // Swerve CAN IDs.
        public static final int CANID_FLSTEER_MOTOR             = 13;   //Orange
        public static final int CANID_FRSTEER_MOTOR             = 14;   //Yellow
        public static final int CANID_BLSTEER_MOTOR             = 15;   //Green
        public static final int CANID_BRSTEER_MOTOR             = 16;   //Blue
        public static final int CANID_FLSTEER_ENCODER           = 23;   //Orange
        public static final int CANID_FRSTEER_ENCODER           = 24;   //Yellow
        public static final int CANID_BLSTEER_ENCODER           = 25;   //Green
        public static final int CANID_BRSTEER_ENCODER           = 26;   //Blue
        // Left Shooter CAN IDs.
        public static final int CANID_LSHOOTER_PRIMARY_MOTOR    = 7;    //Purple
        public static final int CANID_LSHOOTER_FOLLOWER_MOTOR   = 8;    //Gray
        public static final int CANID_LSHOOTER_TILT_MOTOR       = 9;    //White
        public static final int CANID_LTRANSFER_MOTOR           = 37;   //Purple
        // Right Shooter CAN IDs.
        public static final int CANID_RSHOOTER_PRIMARY_MOTOR    = 27;   //Purple
        public static final int CANID_RSHOOTER_FOLLOWER_MOTOR   = 28;   //Gray
        public static final int CANID_RSHOOTER_TILT_MOTOR       = 29;   //White
        public static final int CANID_RTRANSFER_MOTOR           = 38;   //Gray
        // Common Shooter CAN IDs.
        public static final int CANID_TURRET_MOTOR              = 39;   //White
        public static final int CANID_TURRET_ABS_ENCODER        = 58;   //Gray
        public static final int CANID_FEEDER_MOTOR              = 47;   //Purple
        // Intake CAN IDs
        public static final int CANID_INTAKE_MOTOR              = 48;   //Gray
        public static final int CANID_INTAKE_DEPLOYER_ENCODER   = 49;   //White
        // Climber CAN IDs
        public static final int CANID_CLIMBER_MOTOR             = 57;   //Purple

        // Analog Input ports.
        public static final int AIN_ULTRASONIC                  = 0;
        public static final int AIN_PRESSURE_SENSOR             = 0;

        // Digital Input/Output ports.

        // PWM channels.
        public static final int NUM_LEDS                        = 209;
        public static final int PWM_CHANNEL_LED                 = 0;

        // Relay channels.

        // Pneumatic channels.

        // PDP Channels.
        public static final ModuleType PDP_MODULE_TYPE          = ModuleType.REV;

        public static final double BATTERY_CAPACITY_WATT_HOUR   = 18.0*12.0;
    }   //class HwConfig

    /**
     * This class contains Robot parameters.
     */
    public static class Robot
    {
        public static final String VOL_PATH                     = "/u";
        public static final String DEF_VOL_PATH                 = Filesystem.getOperatingDirectory().getPath();
        public static final String TEAM_FOLDER_NAME             = "/trc492";
        public static String teamFolderPath                     = VOL_PATH + TEAM_FOLDER_NAME;
        public static final String LOG_FOLDER_NAME              = "/tracelogs";
        public static final String STEER_ZERO_CAL_FILE_NAME     = "/SteerZeroCalibration.txt";
        public static final TrcDriveBase.BaseParams baseParams  = getRobotBaseParams();

        /**
         * This method returns the drive base parameters of the selected robot type, including the robot dimensions.
         *
         * @return selected drive base parameters.
         */
        private static TrcDriveBase.BaseParams getRobotBaseParams()
        {
            TrcDriveBase.BaseParams baseParams;

            switch (Preferences.robotType)
            {
                case RebuiltRobot:
                    baseParams = DriveBase.RebuiltRobotInfo.baseParams;
                    break;

                case VisionOnly:
                default:
                    // Empty parameters, so that code that uses them doesn't get a null pointer.
                    baseParams = new TrcDriveBase.BaseParams();
                    break;
            }

            return baseParams;
        }   //getRobotBaseParams
    }   //class Robot

    /**
     * This class contains season specific game element information.
     */
    public static class Game
    {
        //
        // Game time.
        //
        public static final double AUTONOMOUS_PERIOD            = 20.0;     // in seconds
        public static final double TELEOP_PERIOD                = 140.0;    // in seconds
        public static final double ENDGAME_THRESHOLD            = 30.0;     // in seconds
        public static final double SHIFT_THRESHOLD              = 2.0;
        public static final double[] SHIFTS                     = new double[] {10, 35, 60, 85, 110, 140};
        //
        // Field configuration and dimensions in inches.
        //
        public static final boolean mirroredField               = false;
        public static final double fieldWidth                   = FrcField.getFieldWidth();     //317.69
        public static final double fieldLength                  = FrcField.getFieldLength();    //651.22
        public static final double halfFieldWidth               = fieldWidth / 2.0;             //158.845
        public static final double halfFieldLength              = fieldLength / 2.0;            //325.61
        //
        // AprilTag Poses
        //
        private static TrcPose2d[] getAprilTagFieldPoses()
        {
            TrcPose2d[] poses = new TrcPose2d[32];

            for (int i = 0; i < poses.length; i++)
            {
                poses[i] = FrcField.getAprilTagFieldPose(i + 1);
                TrcDbgTrace.globalTraceDebug("AprilTagPoses", "[%d] %s", i, poses[i]);
            }

            return poses;
        }   //getAprilTagFieldPoses

        public static final TrcPose2d[] aprilTagFieldPoses      = getAprilTagFieldPoses();
        public static final int[] blueHubAprilTags              = new int[] {10, 2, 5, 9, 11, 8, 3, 4};
        public static final int[] redHubAprilTags               = new int[] {26, 18, 21, 25, 24, 27, 19, 20};
        public static final int[] anyHubAprilTags               =
            new int[] {10, 26, 2, 18, 5, 21, 9, 25, 11, 24, 8, 27, 3, 19, 4, 20};
        public static final int[] blueTowerAprilTags            = new int[] {31, 32};
        public static final int[] redTowerAprilTags             = new int[] {15, 16};
        //
        // Robot starting positions.
        //
        public static final double STARTPOS_BLUE_SIDE_X         = 156.61 + Robot.baseParams.robotLength / 2.0;  //173.61
        public static final double STARTPOS_BLUE_CENTER_X       = 156.61 - Robot.baseParams.robotLength / 2.0;  //139.61
        public static final double STARTPOS_OUTPOST_Y           = 17.22;
        public static final double STARTPOS_CENTER_Y            = fieldWidth / 2.0;                     //158.845
        public static final double STARTPOS_DEPOT_Y             = fieldWidth - STARTPOS_OUTPOST_Y;      //300.47

        public static final TrcPose2d STARTPOS_BLUE_OUTPOST     =           // (173.61,17.22,90.0)
            new TrcPose2d(STARTPOS_BLUE_SIDE_X, STARTPOS_OUTPOST_Y, 90.0);
        public static final TrcPose2d STARTPOS_BLUE_CENTER      =           // (139.61,158.845,-180.0)
            new TrcPose2d(STARTPOS_BLUE_CENTER_X, STARTPOS_CENTER_Y, -180.0);
        public static final TrcPose2d STARTPOS_BLUE_DEPOT       =           // (173.61,300.47,-90.0)
            new TrcPose2d(STARTPOS_BLUE_SIDE_X, STARTPOS_DEPOT_Y, -90.0);
        public static final TrcPose2d[] blueStartPoses          =
        {
            STARTPOS_BLUE_OUTPOST, STARTPOS_BLUE_CENTER, STARTPOS_BLUE_DEPOT
        };
        //
        // Robot field positions.
        //
        public static final TrcPose2d BLUE_HUB_POSE             =           // (182.11,158.845,0.0)
            new TrcPose2d(182.11, fieldWidth/2.0, 0.0);
        public static final TrcPose2d BLUE_HUB_BACK_CENTER_POSE =           // (215.87,158.845,0.0)
            new TrcPose2d(182.11 + 33.76, fieldWidth/2.0, 0.0);
        public static final TrcPose2d BLUE_PASSBACK_AUDIENCE_SIDE =         // (78.305,238.2675,0.0)
            new TrcPose2d(78.305, fieldWidth*3.0/4.0, 0.0);
        public static final TrcPose2d BLUE_PASSBACK_SCORETABLE_SIDE =       // (78.305,79.4225,0.0)
            new TrcPose2d(78.305, fieldWidth/4.0, 0.0);
        public static final TrcPose2d RED_PASSBACK_AUDIENCE_SIDE =          // (572.915,238.2675,0.0)
            new TrcPose2d(fieldLength - 78.305, fieldWidth*3.0/4.0, 0.0);
        public static final TrcPose2d RED_PASSBACK_SCORETABLE_SIDE =        // (572.915,79.4225,0.0)
            new TrcPose2d(fieldLength - 78.305, fieldWidth/4.0, 0.0);
        public static final double HUB_WIDTH                    = 60.0;     // inches
        public static final double deadZoneAngleRad             =           // 19.761664387128421576707179475099 deg
            Math.atan2(fieldWidth/2.0 - Math.abs(BLUE_PASSBACK_SCORETABLE_SIDE.y) - HUB_WIDTH/2.0,  //49.4225
                       BLUE_HUB_BACK_CENTER_POSE.x - BLUE_PASSBACK_SCORETABLE_SIDE.x);              //137.565
        public static final double deadZoneLength               = HUB_WIDTH/2.0/Math.tan(deadZoneAngleRad); //83.503465020992462947038292275785
        public static final TrcPose2d BLUE_HUB_DEAD_ZONE_CENTER_POSE =      // (299.373465,158.845,0.0)
            new TrcPose2d(BLUE_HUB_BACK_CENTER_POSE.x + deadZoneLength, fieldWidth/2.0, 0.0);
        public static final TrcPose2d BLUE_OUTPOST_PICKUP_POSE  =           // (14.0,26.22,180.0)
            new TrcPose2d(Robot.baseParams.robotLength/2.0 - 3.0, 26.22, 180.0);
        public static final TrcPose2d BLUE_DEPOT_PICKUP_POSE    =           // (60.0,233.69,-180.0)
            new TrcPose2d(60.0, fieldWidth - 84.0, -180.0);
        public static final TrcPose2d BLUE_OUTPOST_NEUTRAL_PICKUP_POSE =    // (301.61,55.89,90.0)
            new TrcPose2d(fieldLength / 2.0 - 24.0, 55.89, 90.0);
        public static final TrcPose2d BLUE_DEPOT_NEUTRAL_PICKUP_POSE =      // (301.61,261.8,-90.0)
            new TrcPose2d(fieldLength / 2.0 - 24.0, fieldWidth - 55.89, -90.0);

        public static final TrcPose2d BLUE_CLIMB_LOOKOUT_POSE   =
            new TrcPose2d(65.0, 170.22, 180.0); // TODO: Fine tune x and y
        public static final TrcPose2d BLUE_DEPOT_CLIMB_POSE     =
            new TrcPose2d(42.29, 190.95, 90.0); // TODO: Determine x and y
        public static final TrcPose2d BLUE_OUTPOST_CLIMB_POSE   =
            new TrcPose2d(43.29, 105.95, -90.0); // TODO: Determine x and y

        // Alliance zone ends at the far edge of the 2-inch robot starting line (156.61 + 2.0 inches).
        // A robot may shoot while its bumpers overlap the alliance zone. The robot is 34 inches square, so
        // its bumpers still overlap the line with its center up to half a robot length beyond it.
        public static final double allianceZoneBoundaryX       = 156.61 + 2.0;
        public static final double allianceShootingLimitX      = allianceZoneBoundaryX + Robot.baseParams.robotLength/2.0;
        public static final double[] fieldLengthTriggerPoints   = new double[]
        {
            // 175.61, 215.87, 299.373465, 325.61
            allianceShootingLimitX, BLUE_HUB_BACK_CENTER_POSE.x, BLUE_HUB_DEAD_ZONE_CENTER_POSE.x, halfFieldLength,
            // 351.846535, 435.35
            fieldLength - BLUE_HUB_DEAD_ZONE_CENTER_POSE.x, fieldLength - BLUE_HUB_BACK_CENTER_POSE.x,
            // 475.61
            fieldLength - allianceShootingLimitX
        };
        // Field width zones along Y (left positive): zone 0 is the scoring table side (Y below the hub), zone 3 the
        // far side.
        public static final double[] fieldWidthTriggerPoints    = new double[]
        {
            // 128.845, 158.845, 188.845
            halfFieldWidth - HUB_WIDTH/2.0, halfFieldWidth, halfFieldWidth + HUB_WIDTH/2.0
        };

        // public static final TrcPose2d[] blueDoubleSweepMainDepotPath = new TrcPose2d[] {
        //     new TrcPose2d(281.61, 295.80, -90.00),
        //     new TrcPose2d(301.61, 261.80, -90.00),
        //     new TrcPose2d(301.61, 166.80, -90.00),
        //     new TrcPose2d(301.61, 285.80, 0.00),
        //     new TrcPose2d(143.73, 292.80, 0.00),
        //     new TrcPose2d(257.41, 292.80, 0.00),
        //     new TrcPose2d(268.61, 187.68, -90.00),
        //     new TrcPose2d(246.89, 139.89, -180.00),
        //     new TrcPose2d(230.60, 190.62, 90.00),
        //     new TrcPose2d(227.88, 210.61, 45.00),
        //     new TrcPose2d(60.82, 210.61, 45.00)
        // };

        // public static final TrcPose2d[] blueDoubleSweepMainOutpostPath = new TrcPose2d[] {
        //     new TrcPose2d(281.61, 21.89, 90.00),
        //     new TrcPose2d(301.61, 55.89, 90.00),
        //     new TrcPose2d(301.61, 150.89, 90.00),
        //     new TrcPose2d(301.61, 31.89, 0.00),
        //     new TrcPose2d(143.73, 24.89, 0.00),
        //     new TrcPose2d(257.41, 24.89, 0.00),
        //     new TrcPose2d(268.61, 130.01, 90.00),
        //     new TrcPose2d(246.89, 177.80, 180.00),
        //     new TrcPose2d(230.60, 137.07, -90.00),
        //     new TrcPose2d(227.88, 107.08, -135.00),
        //     new TrcPose2d(119.82, 107.08, -135.00)
        // };

        // public static final TrcPose2d[] blueDoubleSweepDepotTrenchPath = new TrcPose2d[] {
        //     new TrcPose2d(281.61, 295.80, -90.00),
        //     new TrcPose2d(301.61, 261.80, -90.00),
        //     new TrcPose2d(301.61, 166.80, -90.00),
        //     new TrcPose2d(301.61, 285.80, 0.00),
        //     new TrcPose2d(147.73, 292.80, 0.00),
        //     new TrcPose2d(257.41, 292.80, 0.00),
        //     new TrcPose2d(268.61, 187.68, -90.00),
        //     new TrcPose2d(246.89, 139.89, -180.00),
        //     new TrcPose2d(232.34, 186.60, 90.00),
        //     new TrcPose2d(227.34, 235.47, 90.00),
        //     new TrcPose2d(270.81, 275.60, 90.00),
        //     new TrcPose2d(250.01, 290.20, 0.00),
        //     new TrcPose2d(147.73, 293.52, 0.00)
        // };

        // public static final TrcPose2d[] blueDoubleSweepOutpostTrenchPath = new TrcPose2d[] {
        //     new TrcPose2d(281.61, 21.89, 90.00),
        //     new TrcPose2d(301.61, 55.89, 90.00),
        //     new TrcPose2d(301.61, 150.89, 90.00),
        //     new TrcPose2d(301.61, 31.89, 0.00),
        //     new TrcPose2d(143.73, 24.89, 0.00),
        //     new TrcPose2d(257.41, 24.89, 0.00),
        //     new TrcPose2d(268.61, 130.01, 90.00),
        //     new TrcPose2d(246.89, 177.80, 180.00),
        //     new TrcPose2d(232.34, 131.09, -90.00),
        //     new TrcPose2d(227.34, 82.22, -90.00),
        //     new TrcPose2d(275.81, 42.09, -90.00),
        //     new TrcPose2d(250.01, 27.49, 0.00),
        //     new TrcPose2d(123.46, 24.17, 0.00)
        // };

        public static final TrcPose2d[] blueDoubleSweepDepotTrenchPath = new TrcPose2d[] {
            new TrcPose2d(281.61, 295.80, -90.00),
            new TrcPose2d(311.61, 261.80, -110.00),
            new TrcPose2d(311.61, 166.80, -110.00),
            new TrcPose2d(301.61, 278.80, 0.00),
            new TrcPose2d(151.73, 284.80, 0.00),
            new TrcPose2d(233.32, 293.58, 0.00),
            new TrcPose2d(231.80, 276.59, -90.00),
            new TrcPose2d(231.80, 184.12, -90.00),
            new TrcPose2d(251.24, 139.05, 90.00),
            new TrcPose2d(274.59, 182.93, 90.00),
            new TrcPose2d(280.56, 253.39, 90.00),
            new TrcPose2d(267.53, 280.84, 0.00),
            new TrcPose2d(151.73, 290.29, 0.00)
        };

        public static final TrcPose2d[] blueDoubleSweepOutpostTrenchPath = new TrcPose2d[] {
            new TrcPose2d(281.61, 21.89, 90.00),
            new TrcPose2d(311.61, 55.89, 110.00),
            new TrcPose2d(311.61, 150.89, 110.00),
            new TrcPose2d(301.61, 38.89, 0.00),
            new TrcPose2d(151.73, 32.89, 0.00),
            new TrcPose2d(233.32, 24.11, 0.00),
            new TrcPose2d(231.80, 41.10, 90.00),
            new TrcPose2d(231.80, 133.57, 90.00),
            new TrcPose2d(251.24, 178.64, -90.00),
            new TrcPose2d(274.59, 134.76, -90.00),
            new TrcPose2d(280.56, 64.30, -90.00),
            new TrcPose2d(267.53, 36.85, 0.00),
            new TrcPose2d(151.73, 27.40, 0.00)
        };

        // Main auto path:
        public static final TrcPose2d[] blueDoubleSweepDepotShallowPath = new TrcPose2d[] {
            new TrcPose2d(265.24, 295.01, -90.00),
            new TrcPose2d(279.38, 252.57, -110.00),
            new TrcPose2d(279.38, 172.06, -110.00),
            new TrcPose2d(237.42, 158.46, 90.00),
            new TrcPose2d(234.60, 250.94, 90.00),
            new TrcPose2d(255.22, 287.01, 0.00),
            new TrcPose2d(141.75, 291.01, 0.00)
        };

        // Main auto path:
        public static final TrcPose2d[] blueDoubleSweepOutpostShallowPath = new TrcPose2d[] {
            new TrcPose2d(265.24, 22.68, 90.00),
            new TrcPose2d(279.38, 65.12, 110.00),
            new TrcPose2d(279.38, 145.63, 110.00),
            new TrcPose2d(237.42, 159.23, -90.00),
            new TrcPose2d(234.60, 66.75, -90.00),
            new TrcPose2d(255.22, 30.68, 0.00),
            new TrcPose2d(141.75, 26.68, 0.00)
        };

        // Disrupt auto path:
        // public static final TrcPose2d[] blueDoubleSweepDepotShallowPath = new TrcPose2d[] {
        //     new TrcPose2d(226.62, 298.27, -90.00),
        //     new TrcPose2d(302.23, 275.42, -74.48),
        //     new TrcPose2d(337.59, 242.78, -74.00),
        //     new TrcPose2d(335.57, 194.37, -178.64),
        //     new TrcPose2d(288.09, 230.81, 124.22),
        //     new TrcPose2d(255.22, 287.01, -0.25),
        //     new TrcPose2d(141.75, 291.01, 0.00)
        // };

        // Disrupt auto path:
        // public static final TrcPose2d[] blueDoubleSweepOutpostShallowPath = new TrcPose2d[] {
        //     new TrcPose2d(226.62, 19.42, 90.00),
        //     new TrcPose2d(302.23, 42.27, 74.48),
        //     new TrcPose2d(337.59, 74.91, 74.00),
        //     new TrcPose2d(335.57, 123.32, 178.64),
        //     new TrcPose2d(288.09, 86.88, -124.22),
        //     new TrcPose2d(255.22, 30.68, 0.25),
        //     new TrcPose2d(141.75, 26.68, 0.00)
        // };

        // public static final TrcPose2d[] blueDoubleSweepDepotBumpPath = new TrcPose2d[] {
        //     new TrcPose2d(281.61, 295.80, -90.00),
        //     new TrcPose2d(301.61, 261.80, -90.00),
        //     new TrcPose2d(301.61, 166.80, -90.00),
        //     new TrcPose2d(225.17, 210.09, -135.00),
        //     new TrcPose2d(85.10, 210.09, -135.00),
        //     new TrcPose2d(85.10, 297.12, 0.00),
        //     new TrcPose2d(242.00, 297.12, 0.00),
        //     new TrcPose2d(275.07, 206.15, -90.00),
        //     new TrcPose2d(275.98, 147.50, -180.00),
        //     new TrcPose2d(229.51, 185.51, 135.00),
        //     new TrcPose2d(226.26, 210.09, 135.00),
        //     new TrcPose2d(87.94, 210.06, 135.00)
        // };

        public static final TrcPose2d[] blueDoubleSweepDepotBumpPath = new TrcPose2d[] {
            new TrcPose2d(281.61, 295.80, -90.00),
            new TrcPose2d(311.61, 261.80, -110.00),
            new TrcPose2d(311.61, 166.80, -110.00),
            new TrcPose2d(301.61, 278.80, 0.00),
            new TrcPose2d(151.73, 284.80, 0.00),
            new TrcPose2d(233.32, 287.58, 0.00),
            new TrcPose2d(235.80, 249.59, -90.00),
            new TrcPose2d(235.80, 164.12, -90.00),
            new TrcPose2d(251.24, 119.05, 0.00),
            new TrcPose2d(274.59, 162.93, 90.00),
            new TrcPose2d(274.59, 225.93, 90.00),
            new TrcPose2d(231.14, 225.18, 45.00),
            new TrcPose2d(75.70, 225.09, 45.00)
        };

        public static final TrcPose2d[] blueDoubleSweepOutpostBumpPath = new TrcPose2d[] {
            new TrcPose2d(281.61, 21.89, 90.00),
            new TrcPose2d(311.61, 55.89, 110.00),
            new TrcPose2d(311.61, 150.89, 110.00),
            new TrcPose2d(301.61, 38.89, 0.00),
            new TrcPose2d(151.73, 32.89, 0.00),
            new TrcPose2d(233.32, 30.11, 0.00),
            new TrcPose2d(235.80, 68.10, 90.00),
            new TrcPose2d(235.80, 153.57, 90.00),
            new TrcPose2d(251.24, 198.64, 0.00),
            new TrcPose2d(274.59, 154.76, -90.00),
            new TrcPose2d(274.59, 91.76, -90.00),
            new TrcPose2d(231.14, 92.51, -45.00),
            new TrcPose2d(75.70, 92.60, -45.00)
        };
        
    }   //class Game

}   //class RobotParams
