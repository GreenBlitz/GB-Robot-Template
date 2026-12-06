package frc.robot.vision.cameras.limelight;

import frc.robot.vision.VisionStdDevCalculations;
import frc.utils.math.StandardDeviations2D;

import java.util.function.Supplier;

public class LimelightStdDevCalculations {

	public static Supplier<StandardDeviations2D> getMT1StdDevsCalculation(
			Limelight limelight,
			StandardDeviations2D tagDistanceFactors,
			StandardDeviations2D stdDevFactors,
			StandardDeviations2D visibleTagsExponents,
			StandardDeviations2D stdDevAdditions
	) {
		return () -> VisionStdDevCalculations.byExponentialTagDistanceDividedByPoweredVisibleTags(
				limelight.getMT1RawData().tagCount(),
				limelight.getMT1PrimaryTagPoseInCameraSpace().getTranslation().getNorm(),
				tagDistanceFactors,
				stdDevFactors,
				visibleTagsExponents,
				stdDevAdditions
		);
	}

	public static Supplier<StandardDeviations2D> getMT2StdDevsCalculation(
			Limelight limelight,
			StandardDeviations2D minStdDevs,
			StandardDeviations2D stdDevFactors
	) {
		return () -> VisionStdDevCalculations.byTagDistanceSquared(
				limelight.getMT2PrimaryTagPoseInCameraSpace().getTranslation().getNorm(),
				minStdDevs,
				stdDevFactors
		);
	}

}