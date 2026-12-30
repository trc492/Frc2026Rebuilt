/*
 * TEMPORARY stand-in for the PhotonLib class of the same name, until PhotonLib supports WPILib 2027. It never detects
 * anything. Delete the org/photonvision folder when the PhotonLib vendor library is installed.
 */

package org.photonvision.targeting;

import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.geometry.Transform3d;

public class PhotonTrackedTarget
{
    public int fiducialId = -1;
    public List<TargetCorner> minAreaRectCorners = new ArrayList<>();

    public int getFiducialId()
    {
        return fiducialId;
    }

    public Transform3d getBestCameraToTarget()
    {
        return new Transform3d();
    }

    public double getPoseAmbiguity()
    {
        return -1.0;
    }

    public double getArea()
    {
        return 0.0;
    }

    public double getYaw()
    {
        return 0.0;
    }

    public double getPitch()
    {
        return 0.0;
    }
}
