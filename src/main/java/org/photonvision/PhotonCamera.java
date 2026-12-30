/*
 * TEMPORARY stand-in for the PhotonLib class of the same name, until PhotonLib supports WPILib 2027. It never detects
 * anything. Delete the org/photonvision folder when the PhotonLib vendor library is installed.
 */

package org.photonvision;

import java.util.ArrayList;
import java.util.List;

import org.photonvision.targeting.PhotonPipelineResult;

public class PhotonCamera
{
    public PhotonCamera(String cameraName)
    {
    }

    public List<PhotonPipelineResult> getAllUnreadResults()
    {
        return new ArrayList<>();
    }

    public void setPipelineIndex(int index)
    {
    }
}
