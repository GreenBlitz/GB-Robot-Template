package frc.utils.calibration.camera;

import com.limelightvision.Limelight;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.AngleTransform;
import frc.utils.math.FieldMath;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;

public class CameraPoseCalibration extends Command {

	private final String logPath;
	private final String cameraName;
	private final int neededNumberOfCycles;

	private final Pose3d tagPoseFieldRelative;
	private final Pose2d expectedRobotPoseFieldRelative;
	private final double tagCenterHeightFromGroundMeters;
	private final Angle2d robotYawRelativeToTagFacingYaw;

	private final CameraPoseCalibrationInputsAutoLogged cameraPoseCalibrationInputs;

	private double cameraRobotRelativeRollCosSum = 0, cameraRobotRelativeRollSinSum = 0;
	private double cameraRobotRelativePitchCosSum = 0, cameraRobotRelativePitchSinSum = 0;
	private double cameraRobotRelativeYawCosSum = 0, cameraRobotRelativeYawSinSum = 0;

	private Translation3d robotRelativeCameraTranslationSum;
	private Pose3d currentRobotRelativeCameraPose;

	private Limelight limelight;
	private double lastTimestampSeconds;
	private long lastFrameIndex;
	private int currentCycle;

	/**
	 * Calibrates the robot-relative camera pose in WPILib coordinates (forward, left, up).
	 * Important specifications: tag pose in the field (tagPoseFieldRelative) yaw must be 180 degrees, Y difference from the tag should be 0, the
	 * robot's face that the camera is on should be facing the tag and parallel to it.
	 *
	 * @param cameraName                      - name of the limelight in use
	 * @param neededNumberOfCycles            - number of measurements decided by user
	 * @param robotXAxisDistanceFromTag       - distance of the middle of the robot from the tag, "real life measurement"
	 * @param tagCenterHeightFromGroundMeters - distance of the middle of the tag from the floor, "real life measurement"
	 * @param tagPoseFieldRelative            - position of the tag in the apriltag map on the camera
	 * @param robotYawRelativeToTagFacingYaw  - the robot's yaw relative to its yaw when facing the tag, "real life measurement"
	 */
	public CameraPoseCalibration(
		String logPathPrefix,
		String cameraName,
		int neededNumberOfCycles,
		double robotXAxisDistanceFromTag,
		double tagCenterHeightFromGroundMeters,
		Pose3d tagPoseFieldRelative,
		Angle2d robotYawRelativeToTagFacingYaw
	) {
		this.logPath = logPathPrefix + "/cameraPositionCalibration";
		this.cameraName = cameraName;
		this.neededNumberOfCycles = neededNumberOfCycles;

		this.tagPoseFieldRelative = tagPoseFieldRelative;
		this.expectedRobotPoseFieldRelative = new Pose2d(
			tagPoseFieldRelative.getX() - robotXAxisDistanceFromTag,
			tagPoseFieldRelative.getY(),
			FieldMath.transformAngle(tagPoseFieldRelative.getRotation().toRotation2d(), AngleTransform.INVERT)
		);
		this.tagCenterHeightFromGroundMeters = tagCenterHeightFromGroundMeters;
		this.robotYawRelativeToTagFacingYaw = robotYawRelativeToTagFacingYaw;

		this.cameraPoseCalibrationInputs = new CameraPoseCalibrationInputsAutoLogged();
	}

	@Override
	public void initialize() {
		currentCycle = 0;
		lastTimestampSeconds = 0;
		lastFrameIndex = -1;
		robotRelativeCameraTranslationSum = Translation3d.ZERO;
		cameraRobotRelativeYawCosSum = cameraRobotRelativeYawSinSum = 0;
		cameraRobotRelativePitchCosSum = cameraRobotRelativePitchSinSum = 0;
		cameraRobotRelativeRollCosSum = cameraRobotRelativeRollSinSum = 0;
		if (!Logger.hasReplaySource()) {
			limelight = new Limelight(cameraName)
				.withTelemetry(false)
				.withPoseEstimateConfig_MT1(PoseEstimateConfig.noFiltering());
		}

		Logger.recordOutput(logPath + "/tag/tagPoseFieldRelative", tagPoseFieldRelative);
		Logger.recordOutput(logPath + "/robot/robotPoseFieldRelative", expectedRobotPoseFieldRelative);
	}

	@Override
	public void execute() {
		if (!Logger.hasReplaySource()) {
			cameraPoseCalibrationInputs.cameraPoseFieldRelative = readCameraPose();
		}
		Logger.processInputs(logPath, cameraPoseCalibrationInputs);
		if (cameraPoseCalibrationInputs.cameraPoseFieldRelative.equals(Pose3d.ZERO)) {
			return;
		}

		currentRobotRelativeCameraPose = calculateRobotRelativeCameraPosition();
		sumMeasurementsValues();

		Logger.recordOutput(logPath + "/current/currentPose", currentRobotRelativeCameraPose);
		currentCycle++;
	}

	@Override
	public boolean isFinished() {
		return currentCycle >= neededNumberOfCycles;
	}

	@Override
	public void end(boolean interrupted) {
		if (limelight != null) {
			limelight.close();
			limelight = null;
		}
		if (currentCycle == 0) {
			return;
		}
		Translation3d finalRobotRelativeCameraTranslation = robotRelativeCameraTranslationSum.div(currentCycle);
		Rotation3d finalRobotRelativeCameraRotation = new Rotation3d(
			Math.atan2(cameraRobotRelativeRollSinSum / currentCycle, cameraRobotRelativeRollCosSum / currentCycle),
			Math.atan2(cameraRobotRelativePitchSinSum / currentCycle, cameraRobotRelativePitchCosSum / currentCycle),
			Math.atan2(cameraRobotRelativeYawSinSum / currentCycle, cameraRobotRelativeYawCosSum / currentCycle)
		);

		Pose3d averageRobotRelativeCameraPose = new Pose3d(finalRobotRelativeCameraTranslation, finalRobotRelativeCameraRotation);
		Logger.recordOutput(logPath + "/solution/endPose", averageRobotRelativeCameraPose);
	}

	private Pose3d readCameraPose() {
		var frame = limelight.getLatestResults();
		if (!frame.valid || frame.getAgeSeconds() > Limelight.STALE_FRAME_SECONDS || frame.cameraPoseRobotSpace.length < 6) {
			return Pose3d.ZERO;
		}
		var estimate = limelight.getPoseEstimate(frame, PoseEstimateType.MT1_WPIBLUE);
		if (!estimate.isValid() || estimate.timestampSeconds <= lastTimestampSeconds || (frame.frameIndex >= 0 && frame.frameIndex == lastFrameIndex)) {
			return Pose3d.ZERO;
		}
		lastTimestampSeconds = estimate.timestampSeconds;
		lastFrameIndex = frame.frameIndex;
		// Undo the mount applied by this frame without changing the camera's configuration.
		return frame.getRobotPose(PoseEstimateType.MT1_WPIBLUE)
			.transformBy(new Transform3d(Pose3d.ZERO, frame.getCameraPose_RobotSpace()));
	}

	private Pose3d calculateRobotRelativeCameraPosition() {
		Pose3d expectedRobotPose = new Pose3d(
			expectedRobotPoseFieldRelative.getX(),
			expectedRobotPoseFieldRelative.getY(),
			tagPoseFieldRelative.getZ() - tagCenterHeightFromGroundMeters,
			new Rotation3d(0, 0, expectedRobotPoseFieldRelative.getRotation().getRadians() + robotYawRelativeToTagFacingYaw.getRadians())
		);
		return cameraPoseCalibrationInputs.cameraPoseFieldRelative.relativeTo(expectedRobotPose);
	}

	private void sumMeasurementsValues() {
		robotRelativeCameraTranslationSum = robotRelativeCameraTranslationSum.plus(currentRobotRelativeCameraPose.getTranslation());

		cameraRobotRelativeRollCosSum += Math.cos(currentRobotRelativeCameraPose.getRotation().getX());
		cameraRobotRelativeRollSinSum += Math.sin(currentRobotRelativeCameraPose.getRotation().getX());

		cameraRobotRelativePitchCosSum += Math.cos(currentRobotRelativeCameraPose.getRotation().getY());
		cameraRobotRelativePitchSinSum += Math.sin(currentRobotRelativeCameraPose.getRotation().getY());

		cameraRobotRelativeYawCosSum += Math.cos(currentRobotRelativeCameraPose.getRotation().getZ());
		cameraRobotRelativeYawSinSum += Math.sin(currentRobotRelativeCameraPose.getRotation().getZ());
	}

}
