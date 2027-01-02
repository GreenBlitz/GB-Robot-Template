package frc.robot.vision.cameras.limelight.inputs;

import com.limelightvision.LimelightResults;
import frc.robot.vision.cameras.limelight.LimelightTarget2dValues;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class NeuralDetectionInputs {

	public LimelightTarget2dValues target2dValues = new LimelightTarget2dValues();

	public RawDetection[] rawDetections = new RawDetection[0];

	public long frameIndex = -1;

	public double[] confidences = new double[0];

	public int[] trackIds = new int[0];

	public String[] classNames = new String[0];

	public void update(LimelightResults frame) {
		frameIndex = frame.frameIndex;
		target2dValues = LimelightTarget2dValues.fromFrame(frame);
		int count = frame.detectorTargets.length;
		rawDetections = new RawDetection[count];
		confidences = new double[count];
		trackIds = new int[count];
		classNames = new String[count];
		for (int i = 0; i < count; i++) {
			var target = frame.detectorTargets[i];
			confidences[i] = target.confidence;
			trackIds[i] = target.trackId;
			classNames[i] = target.className;
			var points = target.corners;
			rawDetections[i] = new RawDetection(
				target.classId, target.txDegreesNoCrosshair, target.tyDegreesNoCrosshair, target.targetAreaPercent,
				corner(points, 0, 0), corner(points, 0, 1),
				corner(points, 1, 0), corner(points, 1, 1),
				corner(points, 2, 0), corner(points, 2, 1),
				corner(points, 3, 0), corner(points, 3, 1)
			);
		}
	}

	private static double corner(double[][] points, int index, int axis) {
		return index < points.length && axis < points[index].length ? points[index][axis] : 0;
	}

	public record RawDetection(
		int classId,
		double txnc,
		double tync,
		double ta,
		double corner0_X,
		double corner0_Y,
		double corner1_X,
		double corner1_Y,
		double corner2_X,
		double corner2_Y,
		double corner3_X,
		double corner3_Y
	) {}

}
