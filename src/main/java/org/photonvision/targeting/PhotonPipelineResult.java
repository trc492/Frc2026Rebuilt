/*
 * TEMPORARY stand-in for the PhotonLib class of the same name, until PhotonLib supports WPILib 2027. It never detects
 * anything. Delete the org/photonvision folder when the PhotonLib vendor library is installed.
 */

package org.photonvision.targeting;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public class PhotonPipelineResult
{
    public List<PhotonTrackedTarget> getTargets()
    {
        return new ArrayList<>();
    }

    public boolean hasTargets()
    {
        return false;
    }

    public PhotonTrackedTarget getBestTarget()
    {
        return null;
    }

    public double getTimestampSeconds()
    {
        return 0.0;
    }

    public Optional<MultiTargetPNPResult> getMultiTagResult()
    {
        return Optional.empty();
    }
}
