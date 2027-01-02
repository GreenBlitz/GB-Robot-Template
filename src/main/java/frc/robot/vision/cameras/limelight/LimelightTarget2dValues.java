package frc.robot.vision.cameras.limelight;

import com.limelightvision.LimelightResults;
import frc.constants.MathConstants;
import frc.utils.angle2d.Angle2d;

public record LimelightTarget2dValues(
	boolean isValid,
	int targetCount,
	double targetLatencyMilliseconds,
	double captureLatencyMilliseconds,
	Angle2d targetX,
	Angle2d targetY,
	Angle2d targetXNoCrosshair,
	Angle2d targetYNoCrosshair,
	double targetAreaPercentage,
	int targetID,
	int targetDetectorClassIndex,
	int targetClassifierClassIndex,
	double targetLongSidePixels,
	double targetShortSidePixels,
	double targetHorizontalExtentPixels,
	double targetVerticalExtentPixels,
	Angle2d targetSkew
) {

	public LimelightTarget2dValues() {
		this(
			false,
			0,
			0,
			0,
			MathConstants.ZERO_DEGREES,
			MathConstants.ZERO_DEGREES,
			MathConstants.ZERO_DEGREES,
			MathConstants.ZERO_DEGREES,
			0,
			0,
			0,
			0,
			0,
			0,
			0,
			0,
			MathConstants.ZERO_DEGREES
		);
	}

	public static LimelightTarget2dValues fromFrame(LimelightResults frame) {
		if (!frame.valid) {
			return new LimelightTarget2dValues();
		}
		// LimelightLib 2 doesn't supply the legacy t2d box dimensions or skew.
		return new LimelightTarget2dValues(
			true,
			frame.getTargetCount(),
			frame.targetingLatencyMillis,
			frame.captureLatencyMillis,
			Angle2d.fromDegrees(frame.txDegrees),
			Angle2d.fromDegrees(frame.tyDegrees),
			Angle2d.fromDegrees(frame.txDegreesNoCrosshair),
			Angle2d.fromDegrees(frame.tyDegreesNoCrosshair),
			frame.targetAreaPercent,
			frame.fiducialTargets.length == 0 ? -1 : frame.fiducialTargets[0].fiducialId,
			frame.detectorTargets.length == 0 ? -1 : frame.detectorTargets[0].classId,
			frame.classifierTargets.length == 0 ? -1 : frame.classifierTargets[0].classId,
			0,
			0,
			0,
			0,
			MathConstants.ZERO_DEGREES
		);
	}

}
