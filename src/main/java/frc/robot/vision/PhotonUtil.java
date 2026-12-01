package frc.robot.vision;

import org.photonvision.PhotonCamera;

public class PhotonUtil {

    public static int getMT1TagCount(PhotonCamera camera) {
        return camera.getAllUnreadResults()
                .stream()
                .mapToInt(result -> result.getTargets().size())
                .sum();
    }
}
