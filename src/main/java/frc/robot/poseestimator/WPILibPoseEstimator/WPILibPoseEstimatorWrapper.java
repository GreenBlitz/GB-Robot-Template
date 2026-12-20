package frc.robot.poseestimator.WPILibPoseEstimator;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.Odometry;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import frc.robot.orientation.OrientationSupplier;
import frc.robot.vision.RobotPoseObservation;
import frc.robot.poseestimator.IPoseEstimator;
import frc.robot.poseestimator.OdometryData;
import frc.utils.angle2d.Angle2d;
import frc.utils.buffers.RingBuffer.RingBuffer;
import frc.utils.math.StatisticsMath;
import frc.utils.pose.PoseUtil;
import org.littletonrobotics.junction.Logger;

import java.util.Optional;

public class WPILibPoseEstimatorWrapper implements IPoseEstimator {

	private final String logPath;
	private final SwerveDriveKinematics kinematics;
	private final Odometry<SwerveModulePosition[]> odometryEstimator;
	private final PoseEstimator<SwerveModulePosition[]> poseEstimator;
	private final RingBuffer<Angle2d> poseToOrientationSupplierYawDifferenceBuffer;
	private final TimeInterpolatableBuffer<Angle2d> orientationSupplierYawBuffer;
	private final TimeInterpolatableBuffer<Translation3d> imu3DAccelerationGBuffer;
	private OrientationSupplier orientationSupplier;
	private RobotPoseObservation lastVisionObservation;
	private OdometryData lastOdometryData;
	private boolean isOrientationSupplierOffsetCalibrated;

	public WPILibPoseEstimatorWrapper(
		String logPath,
		SwerveDriveKinematics kinematics,
		OrientationSupplier orientationSupplier,
		SwerveModulePosition[] initialModulePositions,
		SwerveModuleState[] initialModuleStates,
		Translation3d initialIMUXYAccelerationG,
		double initialTimestampSeconds
	) {
		this.logPath = logPath;
		this.kinematics = kinematics;
		this.odometryEstimator = new Odometry<>(
			kinematics,
			Angle2d.fromRadians(orientationSupplier.getLatestOrientation().getZ()).toRotation2d(),
			initialModulePositions,
			WPILibPoseEstimatorConstants.STARTING_ODOMETRY_POSE
		);
		this.poseEstimator = new PoseEstimator<>(
			kinematics,
			odometryEstimator,
			WPILibPoseEstimatorConstants.DEFAULT_ODOMETRY_STD_DEV.asColumnVector(),
			WPILibPoseEstimatorConstants.DEFAULT_VISION_STD_DEV.asColumnVector()
		);
		this.lastOdometryData = new OdometryData(
			initialTimestampSeconds,
			initialModulePositions,
			initialModuleStates,
			orientationSupplier.getLatestOrientation(),
			Optional.of(initialIMUXYAccelerationG)
		);
		this.orientationSupplier = orientationSupplier;
		this.isOrientationSupplierOffsetCalibrated = false;
		this.poseToOrientationSupplierYawDifferenceBuffer = new RingBuffer<>(
			WPILibPoseEstimatorConstants.POSE_TO_ORIENTATION_SUPPLIER_YAW_DIFFERENCE_BUFFER_SIZE
		);
		this.orientationSupplierYawBuffer = TimeInterpolatableBuffer.createBuffer(WPILibPoseEstimatorConstants.YAW_BUFFER_SIZE_SECONDS);
		this.imu3DAccelerationGBuffer = TimeInterpolatableBuffer
			.createBuffer(WPILibPoseEstimatorConstants.IMU_3D_ACCELERATION_G_BUFFER_SIZE_SECONDS);
	}


	@Override
	public Pose2d getEstimatedPose() {
		return poseEstimator.getEstimatedPosition();
	}

	@Override
	public Optional<Pose2d> getEstimatedPoseAtTimestamp(double timestampSeconds) {
		return poseEstimator.sampleAt(timestampSeconds);
	}

	@Override
	public Pose2d getOdometryPose() {
		return odometryEstimator.getPoseMeters();
	}

	@Override
	public void updateOdometry(OdometryData[] odometryData) {
		for (OdometryData data : odometryData) {
			updateOdometry(data);
		}
	}

	@Override
	public void updateOdometry(OdometryData data) {
		Twist2d changeInPose = kinematics.toTwist2d(lastOdometryData.getWheelPositions(), data.getWheelPositions());
		if (!orientationSupplier.isDataReliable().passesFilter()) {
			data.setOrientation(
				new Rotation3d(
					lastOdometryData.getOrientation().getX(),
					lastOdometryData.getOrientation().getY(),
					Angle2d.fromRadians(lastOdometryData.getOrientation().getZ()).plus(Angle2d.fromRadians(changeInPose.dtheta)).getRadians()
				)
			);
		}

		poseEstimator.updateWithTime(
			data.getTimestampSeconds(),
			Angle2d.fromRadians(data.getOrientation().getZ()).toRotation2d(),
			data.getWheelPositions()
		);
		orientationSupplierYawBuffer.addSample(data.getTimestampSeconds(), Angle2d.fromRadians(data.getOrientation().getZ()));
		data.getIMU3DAccelerationG().ifPresent((acceleration) -> imu3DAccelerationGBuffer.addSample(data.getTimestampSeconds(), acceleration));

		lastOdometryData.setWheelPositions(data.getWheelPositions());
		lastOdometryData.setWheelStates(data.getWheelStates());
		lastOdometryData.setOrientation(data.getOrientation());
		lastOdometryData.setIMU3DAcceleration(data.getIMU3DAccelerationG());
		lastOdometryData.setTimestamp(data.getTimestampSeconds());
	}

	@Override
	public void updateVision(RobotPoseObservation... visionRobotPoseObservations) {
		for (RobotPoseObservation visionRobotPoseObservation : visionRobotPoseObservations) {
			updateVision(visionRobotPoseObservation);
		}
	}

	@Override
	public void resetPose(OdometryData odometryData, Pose2d poseMeters) {
		Logger.recordOutput(logPath + "/lastPoseResetTo", poseMeters);

		poseEstimator.resetPosition(
			Angle2d.fromRadians(odometryData.getOrientation().getZ()).toRotation2d(),
			odometryData.getWheelPositions(),
			poseMeters
		);
		this.lastOdometryData = odometryData;
		poseToOrientationSupplierYawDifferenceBuffer.clear();
		orientationSupplierYawBuffer.addSample(odometryData.getTimestampSeconds(), Angle2d.fromRadians(odometryData.getOrientation().getZ()));
		imu3DAccelerationGBuffer.addSample(odometryData.getTimestampSeconds(), odometryData.getIMU3DAccelerationG().orElse(Translation3d.kZero));
	}

	@Override
	public void resetPose(Pose2d poseMeters) {
		resetPose(lastOdometryData, poseMeters);
	}

	@Override
	public void setHeading(Angle2d newHeading) {
		poseEstimator.resetRotation(newHeading.toRotation2d());
		poseToOrientationSupplierYawDifferenceBuffer.clear();
	}

	@Override
	public void setOrientationSupplier(OrientationSupplier orientationSupplier) {
		this.orientationSupplier = orientationSupplier;
	}

	@Override
	public boolean isOrientationSupplierOffsetCalibrated() {
		return isOrientationSupplierOffsetCalibrated;
	}

	@Override
	public void log() {
		Logger.recordOutput(logPath + "/estimatedPose", getEstimatedPose());
		Logger.recordOutput(logPath + "/odometryPose", getOdometryPose());
		Logger.recordOutput(logPath + "/predictedOdometryPose", getPredictedOdometryPose());
		if (lastVisionObservation != null) {
			Logger.recordOutput(logPath + "/lastVisionObservation/lastObservationSourceCamera", lastVisionObservation.sourceCamera());
			Logger.recordOutput(logPath + "/lastVisionObservation/lastObservation", lastVisionObservation);
		}
		Logger.recordOutput(logPath + "/lastOdometryUpdate", lastOdometryData.getTimestampSeconds());
		Logger.recordOutput(logPath + "/isOrientationSupplierOffsetCalibrated", isOrientationSupplierOffsetCalibrated);

		lastOdometryData.getIMU3DAccelerationG()
			.ifPresent(
				(imu3DAcceleration) -> Logger.recordOutput(
					logPath + "/isAccelerationDetectingCollision",
					PoseUtil.isAccelerationDetectingCollision(
						imu3DAcceleration.toTranslation2d(),
						WPILibPoseEstimatorConstants.MINIMUM_COLLISION_IMU_ACCELERATION_G
					)
				)
			);

		Logger.recordOutput(
			logPath + "/isTilted",
			PoseUtil.isTilted(
				Angle2d.fromRadians(lastOdometryData.getOrientation().getX()),
				Angle2d.fromRadians(lastOdometryData.getOrientation().getY()),
				WPILibPoseEstimatorConstants.MINIMUM_ROBOT_ROLL_TO_CONSIDER_TILTED,
				WPILibPoseEstimatorConstants.MINIMUM_ROBOT_PITCH_TO_CONSIDER_TILTED
			)
		);

		Logger.recordOutput(
			logPath + "/areModulesSkidding",
			PoseUtil.areModulesSkidding(
				kinematics,
				lastOdometryData.getWheelStates(),
				WPILibPoseEstimatorConstants.MINIMUM_SKID_ROBOT_TO_MODULE_VELOCITY_DIFFERENCE_METERS_PER_SECOND,
				WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM
			)
		);

		Logger.recordOutput(logPath + "/isColliding", isColliding(lastVisionObservation.timestampSeconds()));
	}

	private void updateVision(RobotPoseObservation visionRobotPoseObservation) {
		addVisionMeasurement(visionRobotPoseObservation);

		getEstimatedPoseToOrientationSupplierYawDifference(
			orientationSupplierYawBuffer.getSample(visionRobotPoseObservation.timestampSeconds()),
			visionRobotPoseObservation.timestampSeconds()
		).ifPresent(yawDifference -> {
			poseToOrientationSupplierYawDifferenceBuffer.insert(yawDifference);

			if (!isOrientationSupplierOffsetCalibrated) {
				updateIsYawOffsetCalibrated();
			}
		});
	}

	private void updateIsYawOffsetCalibrated() {
		double poseToOrientationSupplierYawDifferenceStdDev = StatisticsMath
			.calculateStandardDeviations(poseToOrientationSupplierYawDifferenceBuffer, Angle2d::getRadians);
		isOrientationSupplierOffsetCalibrated = poseToOrientationSupplierYawDifferenceStdDev
			< WPILibPoseEstimatorConstants.MAX_POSE_TO_ORIENTATION_SUPPLIER_YAW_DIFFERENCE_STD_DEV
			&& poseToOrientationSupplierYawDifferenceBuffer.isFull();
		Logger.recordOutput(logPath + "/poseToOrientationSupplierYawDifferenceStdDev", poseToOrientationSupplierYawDifferenceStdDev);
	}

	public void resetIsYawOffsetCalibrated() {
		poseToOrientationSupplierYawDifferenceBuffer.clear();
		isOrientationSupplierOffsetCalibrated = false;
	}

	private void addVisionMeasurement(RobotPoseObservation visionObservation) {
		poseEstimator.addVisionMeasurement(
			visionObservation.robotPose(),
			visionObservation.timestampSeconds(),
			getCollisionCompensatedVisionStdDevs(visionObservation)
		);
		this.lastVisionObservation = visionObservation;
	}

	private boolean isColliding(double timestampSeconds) {
		return imu3DAccelerationGBuffer.getSample(timestampSeconds)
			.map(
				(imuAccelerationG) -> PoseUtil.isAccelerationDetectingCollision(
					imuAccelerationG.toTranslation2d(),
					WPILibPoseEstimatorConstants.MINIMUM_COLLISION_IMU_ACCELERATION_G
				)
			)
			.orElse(false);
	}

	private Matrix<N3, N1> getCollisionCompensatedVisionStdDevs(RobotPoseObservation visionObservation) {
		return isColliding(visionObservation.timestampSeconds())
			? visionObservation.stdDevs()
				.asColumnVector()
				.minus(WPILibPoseEstimatorConstants.VISION_STD_DEV_COLLISION_REDUCTION.asColumnVector())
			: visionObservation.stdDevs().asColumnVector();
	}

	private Optional<Angle2d> getEstimatedPoseToOrientationSupplierYawDifference(
		Optional<Angle2d> orientationSupplierYaw,
		double timestampSeconds
	) {
		return getEstimatedPoseAtTimestamp(timestampSeconds)
			.flatMap(estimatedPose -> orientationSupplierYaw.map(yaw -> Angle2d.fromRotation2d(estimatedPose.getRotation()).minus(yaw)));
	}

	private Pose2d getPredictedOdometryPose() {
		return poseEstimator.getEstimatedPosition()
			.exp(
				kinematics.toChassisSpeeds(lastOdometryData.getWheelStates())
					.toTwist2d(WPILibPoseEstimatorConstants.ODOMETRY_POSE_PREDICTION_TIME_SECONDS)
			);
	}

}
