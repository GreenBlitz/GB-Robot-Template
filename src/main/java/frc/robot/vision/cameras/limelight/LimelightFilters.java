package frc.robot.vision.cameras.limelight;

import com.limelightvision.PoseEstimate;
import frc.constants.field.Field;
import frc.robot.vision.DetectedObjectType;
import frc.utils.Filter;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.ToleranceMath;
import java.util.Arrays;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;

public class LimelightFilters {

	public static final double DEFAULT_IN_FIELD_TOLERANCE_METERS = 0.1;
	public static final Angle2d DEFAULT_YAW_AT_ANGLE_TOLERANCE = Angle2d.fromDegrees(10);

	public static Filter detectedObjectFilter(GBLimelight limelight) {
		return Filter.nonFilteringFilter();
	}

	public static Filter megaTag1Filter(
		GBLimelight limelight,
		Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
		Supplier<Boolean> isYawCalibrated,
		double robotInFieldToleranceMeters,
		Angle2d yawAtAngleTolerance
	) {
		return megaTagFilter(
			limelight::getMT1RawData,
			wantedYawAtTimestamp,
			isYawCalibrated,
			robotInFieldToleranceMeters,
			yawAtAngleTolerance
		);
	}

	public static Filter megaTag2Filter(
		GBLimelight limelight,
		Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
		Supplier<Boolean> isYawCalibrated,
		double robotInFieldToleranceMeters,
		Angle2d yawAtAngleTolerance
	) {
		return megaTagFilter(
			limelight::getMT2RawData,
			wantedYawAtTimestamp,
			isYawCalibrated,
			robotInFieldToleranceMeters,
			yawAtAngleTolerance
		).and(() -> limelight.getMT2RawData().pose.getRotation().getRadians() != 0.0);
	}

	private static class ObjectDetectionFilters {

		private static Filter onlyTheseTypes(Supplier<String> objectNameSupplier, DetectedObjectType... types) {
			return Filter.orAll(
				Arrays.stream(types)
					.map(objectType -> (Filter) () -> objectType.getName().equals(objectNameSupplier.get()))
					.toArray(Filter[]::new)
			);
		}

	}

	private static Filter megaTagFilter(
		Supplier<PoseEstimate> estimateSupplier,
		Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
		Supplier<Boolean> isYawCalibrated,
		double robotInFieldToleranceMeters,
		Angle2d yawAtAngleTolerance
	) {
		Rectangle2d field = new Rectangle2d(Translation2d.ZERO, new Translation2d(Field.LENGTH_METERS, Field.WIDTH_METERS));
		return () -> {
			var estimate = estimateSupplier.get();
			boolean inField = field.getDistance(estimate.pose.getTranslation()) < robotInFieldToleranceMeters;
			if (!inField) {
				return false;
			}
			if (!isYawCalibrated.get()) {
				return true;
			}
			return wantedYawAtTimestamp.apply(estimate.timestampSeconds)
				.map(expected -> ToleranceMath.isNearWrapped(expected, Angle2d.fromRotation2d(estimate.pose.getRotation()), yawAtAngleTolerance))
				.orElse(true);
		};
	}

}
