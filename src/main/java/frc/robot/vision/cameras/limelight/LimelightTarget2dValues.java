package frc.robot.vision.cameras.limelight;

import com.limelightvision.LimelightResults;
import com.limelightvision.LimelightTarget;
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

	public static final int AMOUNT_OF_TARGET2D_VALUES = 17;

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

	/** For existing t2d arrays. Live camera updates use {@link #fromFrame(LimelightResults)}. */
	public static LimelightTarget2dValues fromArray(double[] target2dArray) {
		if (target2dArray.length == AMOUNT_OF_TARGET2D_VALUES) {
			return new LimelightTarget2dValues(
				target2dArray[0] == 1,
				(int) target2dArray[1],
				target2dArray[2],
				target2dArray[3],
				Angle2d.fromDegrees(target2dArray[4]),
				Angle2d.fromDegrees(target2dArray[5]),
				Angle2d.fromDegrees(target2dArray[6]),
				Angle2d.fromDegrees(target2dArray[7]),
				target2dArray[8],
				(int) target2dArray[9],
				(int) target2dArray[10],
				(int) target2dArray[11],
				target2dArray[12],
				target2dArray[13],
				target2dArray[14],
				target2dArray[15],
				Angle2d.fromDegrees(target2dArray[16])
			);
		} else {
			return new LimelightTarget2dValues();
		}
	}

	public boolean hasTargetGeometry() {
		return targetShortSidePixels > 0;
	}

	/** Match the frame's target offsets, falling back to camera order when they are ambiguous or absent. */
	public static <T extends LimelightTarget> T primaryTarget(LimelightResults frame, T[] targets) {
		for (T target : targets) {
			if (Math.abs(target.txDegrees - frame.txDegrees) < 1e-3 && Math.abs(target.tyDegrees - frame.tyDegrees) < 1e-3
				&& Math.abs(target.txDegreesNoCrosshair - frame.txDegreesNoCrosshair) < 1e-3
				&& Math.abs(target.tyDegreesNoCrosshair - frame.tyDegreesNoCrosshair) < 1e-3) {
				return target;
			}
		}
		return targets.length == 0 ? null : targets[0];
	}

	/**
	 * LimelightLib 2 exposes pixel corners instead of the five t2d box measurements.
	 * Estimate the box from the same exposure. Zero side lengths indicate unavailable geometry.
	 */
	public static LimelightTarget2dValues fromFrame(LimelightResults frame) {
		var tag = primaryTarget(frame, frame.fiducialTargets);
		var detector = primaryTarget(frame, frame.detectorTargets);
		LimelightTarget target = detector != null ? detector : tag;
		if (target == null) {
			target = primaryTarget(frame, frame.retroTargets);
		}

		double width = 0;
		double height = 0;
		double longSide = 0;
		double shortSide = 0;
		double skew = 0;
		if (frame.valid && target != null && hasCorners(target.corners)) {
			double[][] points = target.corners;
			width = extent(points, 1, 0);
			height = extent(points, 0, 1);
			// Try each contour edge as the axis of the enclosing rectangle.
			double smallestArea = Double.POSITIVE_INFINITY;
			for (int i = 0; i < points.length; i++) {
				double[] next = points[(i + 1) % points.length];
				double dx = next[0] - points[i][0];
				double dy = next[1] - points[i][1];
				double length = Math.hypot(dx, dy);
				if (length == 0) {
					continue;
				}
				double a = extent(points, dx / length, dy / length);
				double b = extent(points, -dy / length, dx / length);
				if (a * b < smallestArea) {
					smallestArea = a * b;
					longSide = Math.max(a, b);
					shortSide = Math.min(a, b);
					// Image Y increases downwards. Express the box rotation in [-90, 0] degrees.
					skew = Math.toDegrees(Math.atan2(dy, dx)) % 90;
					if (skew > 0) {
						skew -= 90;
					}
				}
			}
		}

		return new LimelightTarget2dValues(
			frame.valid,
			frame.getTargetCount(),
			frame.targetingLatencyMillis,
			frame.captureLatencyMillis,
			Angle2d.fromDegrees(frame.txDegrees),
			Angle2d.fromDegrees(frame.tyDegrees),
			Angle2d.fromDegrees(frame.txDegreesNoCrosshair),
			Angle2d.fromDegrees(frame.tyDegreesNoCrosshair),
			frame.targetAreaPercent,
			tag == null ? -1 : tag.fiducialId,
			detector == null ? -1 : detector.classId,
			frame.classifierTargets.length == 0 ? -1 : frame.classifierTargets[0].classId,
			longSide,
			shortSide,
			width,
			height,
			Angle2d.fromDegrees(skew)
		);
	}

	private static boolean hasCorners(double[][] points) {
		if (points.length < 3) {
			return false;
		}
		for (double[] point : points) {
			if (point.length < 2 || !Double.isFinite(point[0]) || !Double.isFinite(point[1])) {
				return false;
			}
		}
		return true;
	}

	private static double extent(double[][] points, double x, double y) {
		double min = Double.POSITIVE_INFINITY;
		double max = Double.NEGATIVE_INFINITY;
		for (double[] point : points) {
			double projection = point[0] * x + point[1] * y;
			min = Math.min(min, projection);
			max = Math.max(max, projection);
		}
		return max - min;
	}

}
