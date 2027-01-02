package frc.robot.vision.cameras.limelight.inputs;

import com.limelightvision.LimelightResults;
import frc.robot.vision.cameras.limelight.LimelightTarget2dValues;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;

@AutoLog
public class MTInputs {

	public PoseEstimate mtRawData = new PoseEstimate();

	// AdvantageKit logs arrays separately from fixed-size records.
	public RawFiducial[] rawFiducials = new RawFiducial[0];

	public Pose3d primaryTagPoseInCameraSpace = new Pose3d();

	public long frameIndex = -1;

	public int fieldedTagCount = 0;

	public int rejectionFlags = 0;

	public double[] reportedStdDevs = new double[0];

	public void update(LimelightResults frame, com.limelightvision.PoseEstimate estimate) {
		frameIndex = frame.frameIndex;
		mtRawData = new PoseEstimate(
			estimate.pose,
			estimate.timestampSeconds,
			estimate.latencyMillis,
			estimate.reportedTagCount,
			estimate.tagSpanMeters,
			estimate.avgTagDistanceMeters,
			estimate.avgTagAreaPercent,
			estimate.isMT2()
		);
		fieldedTagCount = estimate.fieldedTagCount;
		rejectionFlags = estimate.rejectionFlags;
		reportedStdDevs = estimate.reportedStdDevs;

		var primary = LimelightTarget2dValues.primaryTarget(frame, estimate.rawFiducials);
		primaryTagPoseInCameraSpace = primary == null ? Pose3d.ZERO : primary.getTargetPose_CameraSpace();
		rawFiducials = new RawFiducial[estimate.rawFiducials.length];
		for (int i = 0; i < rawFiducials.length; i++) {
			var tag = estimate.rawFiducials[i];
			rawFiducials[i] = new RawFiducial(
				tag.fiducialId, tag.txDegreesNoCrosshair, tag.tyDegreesNoCrosshair, tag.targetAreaPercent,
				tag.getDistanceToCamera(), tag.getDistanceToRobot(), tag.ambiguity, tag.fielded
			);
		}
	}

	public record PoseEstimate(
		Pose2d pose,
		double timestampSeconds,
		double latency,
		int tagCount,
		double tagSpan,
		double avgTagDist,
		double avgTagArea,
		boolean isMegaTag2
	) {

		public PoseEstimate() {
			this(Pose2d.ZERO, 0, 0, 0, 0, 0, 0, false);
		}

	}

	public record RawFiducial(
		int id,
		double txnc,
		double tync,
		double ta,
		double distToCamera,
		double distToRobot,
		double ambiguity,
		boolean fielded
	) {}

}
