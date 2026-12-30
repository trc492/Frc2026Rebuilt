/*
 * TEMPORARY stand-in for the PhotonLib class of the same name, until PhotonLib supports WPILib 2027. It never detects
 * anything. Delete the org/photonvision folder when the PhotonLib vendor library is installed.
 */

package org.photonvision.targeting;

import java.util.ArrayList;
import java.util.List;

public class MultiTargetPNPResult
{
    public PnpResult estimatedPose = new PnpResult();
    public List<Short> fiducialIDsUsed = new ArrayList<>();
}
