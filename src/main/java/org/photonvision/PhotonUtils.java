/*
 * TEMPORARY stand-in for the PhotonLib class of the same name, until PhotonLib supports WPILib 2027. It never detects
 * anything. Delete the org/photonvision folder when the PhotonLib vendor library is installed.
 */

package org.photonvision;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Transform3d;

public final class PhotonUtils
{
    public static Pose3d estimateFieldToRobotAprilTag(
        Transform3d cameraToTarget, Pose3d fieldRelativeTagPose, Transform3d cameraToRobot)
    {
        return fieldRelativeTagPose.plus(cameraToTarget.inverse()).plus(cameraToRobot);
    }
}
