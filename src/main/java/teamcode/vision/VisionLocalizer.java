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

package teamcode.vision;

import java.util.List;
import java.util.function.Supplier;

import frclib.vision.FrcPhotonVision;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.pathdrive.TrcPose2d;
import trclib.timer.TrcTimer;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class localizes the robot with the shooter cameras. It has the season specific parts: which cameras to use, when
 * their poses can be trusted and what to show when they see AprilTags. TrcVisionLocalizer does the rest. The cameras
 * turn with the turret, but they don't need a robot pose converter or a camera still check, because Vision computes the
 * robot pose with the turret angle at frame time.
 */
public class VisionLocalizer
{
    // Cameras don't see the AprilTags in every frame.
    private static final double MAX_STANDING_POSE_AGE = 1.0;    // in seconds

    private final String moduleName = getClass().getSimpleName();

    private final Robot robot;
    private final TrcVisionLocalizer trcVisionLocalizer;
    private final List<Supplier<TrcVisionLocalizer.VisionPose>> visionPoseSources;
    // The last pose of any camera, and when its frame was taken.
    private TrcPose2d latestPose = null;
    private double latestPoseTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for accessing drive base odometry and vision.
     */
    public VisionLocalizer(Robot robot)
    {
        this.robot = robot;
        visionPoseSources = List.of(
            getVisionPoseSource(robot.vision.leftShooterVision), getVisionPoseSource(robot.vision.rightShooterVision));
        trcVisionLocalizer = new TrcVisionLocalizer(
            moduleName, robot.robotBase.driveBase,
            new TrcVisionLocalizer.Params()
                .setVisionPoseSource(visionPoseSources.get(0), visionPoseSources.get(1))
                .setVisionStatusCallback(this::visionStatusCallback));
    }   //VisionLocalizer

    /**
     * This method sets the localization mode.
     *
     * @param localizationMode specifies the localization mode.
     * @param positionOnly specifies true to localize robot position only (not heading), false otherwise.
     * @param stabilityCheck specifies true to wait until the robot is still (e.g. it is placed before a match), false
     *        to localize while it is driving.
     */
    public void setLocalizationMode(
        TrcVisionLocalizer.LocalizationMode localizationMode, boolean positionOnly, boolean stabilityCheck)
    {
        trcVisionLocalizer.setLocalizationMode(localizationMode, positionOnly, stabilityCheck);
    }   //setLocalizationMode

    /**
     * This method sets the localization mode at a waypoint of an autonomous path. The robot is localized once at each
     * waypoint, because it would jitter if its pose changed all along the path. When the path is done, vision is
     * blended with odometry again.
     *
     * @param waypointIndex specifies the index of the waypoint, -1 if the path is done.
     */
    public void setWaypointMode(int waypointIndex)
    {
        setLocalizationMode(
            waypointIndex == -1?
                TrcVisionLocalizer.LocalizationMode.Fused: TrcVisionLocalizer.LocalizationMode.OneShot,
            false, false);
    }   //setWaypointMode

    /**
     * This method ends the pre-match Continuous localization when the match starts: it keeps the last stable pose,
     * or switches to OneShot if there was none.
     */
    public void stopContinuousLocalization()
    {
        trcVisionLocalizer.stopContinuousLocalization();
    }   //stopContinuousLocalization

    /**
     * This method returns the method to get the robot field pose from a camera. The camera turns with the turret, so
     * its pose is only valid after the turret is zero calibrated.
     *
     * @param camera specifies the camera, null if it is not used.
     * @return method to get the vision pose, which returns null if there is none.
     */
    private Supplier<TrcVisionLocalizer.VisionPose> getVisionPoseSource(FrcPhotonVision camera)
    {
        return () ->
        {
            TrcVisionLocalizer.VisionPose visionPose =
                camera != null && robot.shooterSubsystem != null && robot.shooterSubsystem.isTurretZeroCalibrated() &&
                robot.dashboard.getBoolean(
                    Dashboard.DBKEY_VISION_RELOCALIZE, RobotParams.Preferences.visionLocalizationEnabled)?
                    camera.getVisionPose(): null;

            if (visionPose != null)
            {
                latestPose = visionPose.pose;
                latestPoseTime = TrcTimer.getCurrentTime() - visionPose.ageSec;
            }

            return visionPose;
        };
    }   //getVisionPoseSource

    /**
     * This method returns where the cameras see a robot that stands still, e.g. before a match. It doesn't change what
     * the drive base thinks. Call it periodically on the main robot thread.
     *
     * @return field pose of the robot in inches and degrees, null if the cameras have not seen enough AprilTags lately.
     */
    public TrcPose2d getStandingRobotPose()
    {
        if (trcVisionLocalizer.getLocalizationMode() == TrcVisionLocalizer.LocalizationMode.Disabled)
        {
            // A frame can only be read once. While the localizer is on, it reads them.
            for (Supplier<TrcVisionLocalizer.VisionPose> source: visionPoseSources) source.get();
        }

        return latestPose != null && TrcTimer.getCurrentTime() - latestPoseTime <= MAX_STANDING_POSE_AGE?
            latestPose: null;
    }   //getStandingRobotPose

    /**
     * This method is called when the cameras start or stop seeing AprilTags.
     *
     * @param seen specifies true if they see AprilTags, false if not.
     */
    private void visionStatusCallback(boolean seen)
    {
        if (robot.ledIndicator != null)
        {
            robot.ledIndicator.setStatusPatternState(LEDIndicator.APRILTAG_FOUND, seen);
        }
    }   //visionStatusCallback

}   //class VisionLocalizer
