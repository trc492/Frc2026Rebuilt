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
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,g
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import org.junit.jupiter.api.Test;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import frclib.vision.FrcPhotonVision;
import trclib.pathdrive.TrcPose2d;
import trclib.robotcore.TrcField;
import trclib.vision.TrcVision;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class sends a picture of a simulated camera through PhotonLib and our vision code, and checks the robot pose and
 * the age of the picture. Run it after every update of PhotonLib.
 */
class PhotonVisionTest
{
    private static final double LATENCY = 0.03;     // in seconds

    /**
     * This method checks the robot pose from one and from several AprilTags, in the frame of this robot.
     *
     * @throws InterruptedException if the test is stopped.
     */
    @Test
    void findsRobotOnField() throws InterruptedException
    {
        HAL.initialize();
        TrcField.setField(Fields.FRC_2026_REBUILT_WELDED);
        TrcField.getField().setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);

        // In front of the blue hub, looking at AprilTags 25 and 26. The camera is turned and not in the center.
        TrcPose2d expected = new TrcPose2d(67.8, 147.0, -8.0);
        FrcPhotonVision camera = new FrcPhotonVision(
            new TrcVision.CameraInfo().setCameraInfo("TestCamera", 640, 480)
                .setCameraPose(8.0, 3.0, 19.26, 0.0, -25.0, 10.0),
            target -> 0.0, null);
        SimCameraProperties properties = new SimCameraProperties();
        properties.setCalibration(640, 480, Rotation2d.fromDegrees(80.0));
        properties.setFPS(50.0);
        properties.setAvgLatencyMs(LATENCY*1000.0);

        try (PhotonCameraSim cameraSim = new PhotonCameraSim(camera, properties, TrcField.getField()))
        {
            cameraSim.enableRawStream(false);
            cameraSim.enableProcessedStream(false);
            VisionSystemSim visionSim = new VisionSystemSim("Test");
            visionSim.addAprilTags(TrcField.getField());
            visionSim.addCamera(cameraSim, camera.getRobotToCamera(0.0));

            takePictures(visionSim, expected.toPose2d());
            FrcPhotonVision.TargetInfo target = camera.getBestDetectedAprilTag(null);
            assertNotNull(target);
            checkPose(expected, target.getRobotPose());

            takePictures(visionSim, expected.toPose2d());
            TrcVisionLocalizer.VisionPose visionPose = camera.getVisionPose();
            assertNotNull(visionPose);
            checkPose(expected, visionPose.pose);
            // The clock of PhotonLib is the one that our code compares with.
            assertEquals(LATENCY, visionPose.ageSec, 0.25);
        }
        camera.close();
    }   //findsRobotOnField

    /**
     * This method lets the simulated camera take a few pictures of a robot that stands still.
     *
     * @param visionSim specifies the simulated vision system.
     * @param robotPose specifies where the robot is, in meters.
     * @throws InterruptedException if the test is stopped.
     */
    private void takePictures(VisionSystemSim visionSim, Pose2d robotPose) throws InterruptedException
    {
        for (int i = 0; i < 5; i++)
        {
            visionSim.update(robotPose);
            Thread.sleep(25);
        }
    }   //takePictures

    /**
     * This method checks a robot pose.
     *
     * @param expected specifies where the robot is.
     * @param actual specifies where vision says it is.
     */
    private void checkPose(TrcPose2d expected, TrcPose2d actual)
    {
        assertEquals(expected.x, actual.x, 0.1);
        assertEquals(expected.y, actual.y, 0.1);
        assertEquals(expected.angle, actual.angle, 0.1);
    }   //checkPose

}   //class PhotonVisionTest
