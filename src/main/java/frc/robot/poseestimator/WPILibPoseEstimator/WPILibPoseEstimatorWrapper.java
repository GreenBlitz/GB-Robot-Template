package frc.robot.poseestimator.WPILibPoseEstimator;

import frc.robot.poseestimator.IPoseEstimator;
import frc.robot.poseestimator.OdometryData;
import frc.robot.vision.RobotPoseObservation;
import frc.utils.buffers.RingBuffer.RingBuffer;
import frc.utils.math.StatisticsMath;
import frc.utils.pose.PoseUtil;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.estimator.PoseEstimator;
import org.wpilib.math.geometry.*;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.Odometry;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class WPILibPoseEstimatorWrapper implements IPoseEstimator {

  private final String logPath;
  private final SwerveDriveKinematics kinematics;
  private final Odometry<SwerveModulePosition[]> odometryEstimator;
  private final PoseEstimator<SwerveModulePosition[]> poseEstimator;
  private final RingBuffer<Rotation2d> poseToIMUYawDifferenceBuffer;
  private final TimeInterpolatableBuffer<Rotation2d> imuYawBuffer;
  private final TimeInterpolatableBuffer<Translation3d> imu3DAccelerationGBuffer;
  private RobotPoseObservation lastVisionObservation;
  private OdometryData lastOdometryData;
  private boolean isIMUOffsetCalibrated;

  public WPILibPoseEstimatorWrapper(
      String logPath,
      SwerveDriveKinematics kinematics,
      SwerveModulePosition[] initialModulePositions,
      SwerveModuleVelocity[] initialModuleVelocities,
      Rotation3d initialIMUOrientation,
      Translation3d initialIMUXYAccelerationG,
      double initialTimestampSeconds) {
    this.logPath = logPath;
    this.kinematics = kinematics;
    this.odometryEstimator =
        new Odometry<>(
            kinematics,
            Rotation2d.fromRadians(initialIMUOrientation.getZ()),
            initialModulePositions,
            WPILibPoseEstimatorConstants.STARTING_ODOMETRY_POSE);
    this.poseEstimator =
        new PoseEstimator<>(
            odometryEstimator,
            WPILibPoseEstimatorConstants.DEFAULT_ODOMETRY_STD_DEV.asColumnVector(),
            WPILibPoseEstimatorConstants.DEFAULT_VISION_STD_DEV.asColumnVector());
    this.lastOdometryData =
        new OdometryData(
            initialTimestampSeconds,
            initialModulePositions,
            initialModuleVelocities,
            Optional.of(initialIMUOrientation),
            Optional.of(initialIMUXYAccelerationG));
    this.isIMUOffsetCalibrated = false;
    this.poseToIMUYawDifferenceBuffer =
        new RingBuffer<>(WPILibPoseEstimatorConstants.POSE_TO_IMU_YAW_DIFFERENCE_BUFFER_SIZE);
    this.imuYawBuffer =
        TimeInterpolatableBuffer.createBuffer(
            WPILibPoseEstimatorConstants.IMU_YAW_BUFFER_SIZE_SECONDS);
    this.imu3DAccelerationGBuffer =
        TimeInterpolatableBuffer.createBuffer(
            WPILibPoseEstimatorConstants.IMU_3D_ACCELERATION_G_BUFFER_SIZE_SECONDS);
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
    return odometryEstimator.getPose();
  }

  @Override
  public void updateOdometry(OdometryData[] odometryData) {
    for (OdometryData data : odometryData) {
      updateOdometry(data);
    }
  }

  @Override
  public void updateOdometry(OdometryData data) {
    Twist2d changeInPose =
        kinematics.toTwist2d(lastOdometryData.getWheelPositions(), data.getWheelPositions());
    if (data.getIMUOrientation().isEmpty()) {
      data.setIMUOrientation(
          new Rotation3d(
              lastOdometryData.getIMUOrientation().get().getX(),
              lastOdometryData.getIMUOrientation().get().getY(),
              Rotation2d.fromRadians(lastOdometryData.getIMUOrientation().get().getZ())
                  .plus(Rotation2d.fromRadians(changeInPose.dtheta))
                  .getRadians()));
    }

    poseEstimator.updateWithTime(
        data.getTimestampSeconds(),
        Rotation2d.fromRadians(data.getIMUOrientation().get().getZ()),
        data.getWheelPositions());
    imuYawBuffer.addSample(
        data.getTimestampSeconds(), Rotation2d.fromRadians(data.getIMUOrientation().get().getZ()));
    data.getIMU3DAccelerationG()
        .ifPresent(
            acceleration ->
                imu3DAccelerationGBuffer.addSample(data.getTimestampSeconds(), acceleration));

    lastOdometryData.setWheelPositions(data.getWheelPositions());
    lastOdometryData.setWheelVelocities(data.getWheelVelocities());
    lastOdometryData.setIMUOrientation(data.getIMUOrientation());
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
        Rotation2d.fromRadians(odometryData.getIMUOrientation().orElse(Rotation3d.ZERO).getZ()),
        odometryData.getWheelPositions(),
        poseMeters);
    this.lastOdometryData = odometryData;
    poseToIMUYawDifferenceBuffer.clear();
    imuYawBuffer.addSample(
        odometryData.getTimestampSeconds(),
        Rotation2d.fromRadians(odometryData.getIMUOrientation().orElse(Rotation3d.ZERO).getZ()));
    imu3DAccelerationGBuffer.addSample(
        odometryData.getTimestampSeconds(),
        odometryData.getIMU3DAccelerationG().orElse(Translation3d.ZERO));
  }

  @Override
  public void resetPose(Pose2d poseMeters) {
    resetPose(lastOdometryData, poseMeters);
  }

  @Override
  public void setHeading(Rotation2d newHeading) {
    poseEstimator.resetRotation(newHeading);
    poseToIMUYawDifferenceBuffer.clear();
  }

  @Override
  public boolean isIMUOffsetCalibrated() {
    return isIMUOffsetCalibrated;
  }

  @Override
  public void log() {
    Logger.recordOutput(logPath + "/estimatedPose", getEstimatedPose());
    Logger.recordOutput(logPath + "/odometryPose", getOdometryPose());
    Logger.recordOutput(logPath + "/predictedOdometryPose", getPredictedOdometryPose());
    if (lastVisionObservation != null) {
      Logger.recordOutput(
          logPath + "/lastVisionObservation/lastObservationSourceCamera",
          lastVisionObservation.sourceCamera());
      Logger.recordOutput(
          logPath + "/lastVisionObservation/lastObservation", lastVisionObservation);
    }
    Logger.recordOutput(logPath + "/lastOdometryUpdate", lastOdometryData.getTimestampSeconds());
    Logger.recordOutput(logPath + "/isIMUOffsetCalibrated", isIMUOffsetCalibrated);

    lastOdometryData
        .getIMU3DAccelerationG()
        .ifPresent(
            imu3DAcceleration ->
                Logger.recordOutput(
                    logPath + "/isAccelerationDetectingCollision",
                    PoseUtil.isAccelerationDetectingCollision(
                        imu3DAcceleration.toTranslation2d(),
                        WPILibPoseEstimatorConstants.MINIMUM_COLLISION_IMU_ACCELERATION_G)));

    lastOdometryData
        .getIMUOrientation()
        .ifPresent(
            imuOrientation ->
                Logger.recordOutput(
                    logPath + "/isTilted",
                    PoseUtil.isTilted(
                        Rotation2d.fromRadians(imuOrientation.getX()),
                        Rotation2d.fromRadians(imuOrientation.getY()),
                        WPILibPoseEstimatorConstants.MINIMUM_TILT_IMU_ROLL,
                        WPILibPoseEstimatorConstants.MINIMUM_TILT_IMU_PITCH)));

    Logger.recordOutput(
        logPath + "/areModulesSkidding",
        PoseUtil.areModulesSkidding(
            kinematics,
            lastOdometryData.getWheelVelocities(),
            WPILibPoseEstimatorConstants
                .MINIMUM_SKID_ROBOT_TO_MODULE_VELOCITY_DIFFERENCE_METERS_PER_SECOND,
            WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM));
  }

  private void updateVision(RobotPoseObservation visionRobotPoseObservation) {
    addVisionMeasurement(visionRobotPoseObservation);

    getEstimatedPoseToIMUYawDifference(
            imuYawBuffer.getSample(visionRobotPoseObservation.timestampSeconds()),
            visionRobotPoseObservation.timestampSeconds())
        .ifPresent(
            yawDifference -> {
              poseToIMUYawDifferenceBuffer.insert(yawDifference);

              if (!isIMUOffsetCalibrated) {
                updateIsIMUOffsetCalibrated();
              }
            });
  }

  private void updateIsIMUOffsetCalibrated() {
    double poseToIMUYawDifferenceStdDev =
        StatisticsMath.calculateStandardDeviations(
            poseToIMUYawDifferenceBuffer, Rotation2d::getRadians);
    isIMUOffsetCalibrated =
        poseToIMUYawDifferenceStdDev
                < WPILibPoseEstimatorConstants.MAX_POSE_TO_IMU_YAW_DIFFERENCE_STD_DEV
            && poseToIMUYawDifferenceBuffer.isFull();
    Logger.recordOutput(logPath + "/poseToIMUOffsetStdDev", poseToIMUYawDifferenceStdDev);
  }

  public void resetIsIMUOffsetCalibrated() {
    poseToIMUYawDifferenceBuffer.clear();
    isIMUOffsetCalibrated = false;
  }

  private void addVisionMeasurement(RobotPoseObservation visionObservation) {
    poseEstimator.addVisionMeasurement(
        visionObservation.robotPose(),
        visionObservation.timestampSeconds(),
        getCollisionCompensatedVisionStdDevs(visionObservation));
    this.lastVisionObservation = visionObservation;
  }

  private Matrix<N3, N1> getCollisionCompensatedVisionStdDevs(
      RobotPoseObservation visionObservation) {
    boolean isColliding =
        imu3DAccelerationGBuffer
            .getSample(visionObservation.timestampSeconds())
            .map(
                imuAccelerationG ->
                    PoseUtil.isAccelerationDetectingCollision(
                        imuAccelerationG.toTranslation2d(),
                        WPILibPoseEstimatorConstants.MINIMUM_COLLISION_IMU_ACCELERATION_G))
            .orElse(false);

    return isColliding
        ? visionObservation
            .stdDevs()
            .asColumnVector()
            .minus(WPILibPoseEstimatorConstants.VISION_STD_DEV_COLLISION_REDUCTION.asColumnVector())
        : visionObservation.stdDevs().asColumnVector();
  }

  private Optional<Rotation2d> getEstimatedPoseToIMUYawDifference(
      Optional<Rotation2d> gyroYaw, double timestampSeconds) {
    return getEstimatedPoseAtTimestamp(timestampSeconds)
        .flatMap(estimatedPose -> gyroYaw.map(yaw -> estimatedPose.getRotation().minus(yaw)));
  }

  private Pose2d getPredictedOdometryPose() {
    return poseEstimator
        .getEstimatedPosition()
        .transformBy(
            kinematics
                .toChassisVelocities(lastOdometryData.getWheelVelocities())
                .toTwist2d(WPILibPoseEstimatorConstants.ODOMETRY_POSE_PREDICTION_TIME_SECONDS)
                .exp());
  }
}
