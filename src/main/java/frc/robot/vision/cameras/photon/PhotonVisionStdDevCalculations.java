package frc.robot.vision.cameras.photon;

import frc.robot.vision.VisionStdDevCalculations;
import frc.utils.math.StandardDeviations2D;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.function.Function;

public class PhotonVisionStdDevCalculations {

    public static Function<EstimatedRobotPose, StandardDeviations2D> getIndependentStdDevsCalculation(
            StandardDeviations2D tagDistanceFactors,
            StandardDeviations2D stdDevFactors,
            StandardDeviations2D visibleTagsExponents,
            StandardDeviations2D stdDevAdditions
    ) {
        return estimatedRobotPose -> VisionStdDevCalculations.byExponentialTagDistanceDividedByPoweredVisibleTags(
                estimatedRobotPose.targetsUsed.size(),
                getAverageTagDistance(estimatedRobotPose),
                tagDistanceFactors,
                stdDevFactors,
                visibleTagsExponents,
                stdDevAdditions
        );
    }

    public static Function<EstimatedRobotPose, StandardDeviations2D> getOrientationRequiringStdDevsCalculation(
            StandardDeviations2D minStdDevs,
            StandardDeviations2D stdDevFactors
    ) {
        return estimatedRobotPose -> VisionStdDevCalculations.byTagDistanceSquared(
                getAverageTagDistance(estimatedRobotPose),
                minStdDevs,
                stdDevFactors
        );
    }

    private static double getAverageTagDistance(EstimatedRobotPose estimatedRobotPose) {
        double totalTagDistance = 0;

        for (PhotonTrackedTarget target : estimatedRobotPose.targetsUsed) {
            totalTagDistance += target.getBestCameraToTarget().getTranslation().getNorm();
        }

        return totalTagDistance / estimatedRobotPose.targetsUsed.size();
    }

}