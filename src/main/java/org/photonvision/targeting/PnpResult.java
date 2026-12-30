/*
 * TEMPORARY stand-in for the PhotonLib class of the same name, until PhotonLib supports WPILib 2027. It never detects
 * anything. Delete the org/photonvision folder when the PhotonLib vendor library is installed.
 */

package org.photonvision.targeting;

import org.wpilib.math.geometry.Transform3d;

public class PnpResult
{
    public Transform3d best = new Transform3d();
}
