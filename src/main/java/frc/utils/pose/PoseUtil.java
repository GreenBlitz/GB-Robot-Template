package frc.utils.pose;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.ToleranceMath;

import java.util.Optional;

public class PoseUtil {

	public static boolean isAccelerationDetectingCollision(Translation2d imuAccelerationG, double minimumIMUAccelerationG) {
		return imuAccelerationG.getNorm() >= minimumIMUAccelerationG;
	}

	public static boolean isColliding(Optional<Translation3d> imu3DAcceleration) {
		return imu3DAcceleration
			.map(
				(imuAccelerationG) -> PoseUtil.isAccelerationDetectingCollision(
					imuAccelerationG.toTranslation2d(),
					WPILibPoseEstimatorConstants.MINIMUM_COLLISION_IMU_ACCELERATION_G
				)
			)
			.orElse(false);
	}

	public static boolean isTilted(
		Angle2d robotRoll,
		Angle2d robotPitch,
		Angle2d minimumRobotRollToConsiderTilted,
		Angle2d minimumRobotPitchToConsiderTilted
	) {
		return Math.abs(robotRoll.getRadians()) >= minimumRobotRollToConsiderTilted.getRadians()
			|| Math.abs(robotPitch.getRadians()) >= minimumRobotPitchToConsiderTilted.getRadians();
	}

	public static boolean areModulesSkidding(
		SwerveDriveKinematics kinematics,
		SwerveModuleState[] moduleStates,
		double minimumSkidRobotToModuleVelocityDifferenceMetersPerSecond,
		double maximumNegligibleVectorNorm
	) {
		ChassisSpeeds swerveVelocity = kinematics.toChassisSpeeds(moduleStates);
		Translation2d swerveTranslationalVelocityMetersPerSecond = new Translation2d(
			swerveVelocity.vxMetersPerSecond,
			swerveVelocity.vyMetersPerSecond
		);

		SwerveModuleState[] moduleRotationalStates = kinematics
			.toSwerveModuleStates(new ChassisSpeeds(0, 0, swerveVelocity.omegaRadiansPerSecond));
		SwerveModuleState[] moduleTranslationalStates = getModuleTranslationalStates(
			moduleStates,
			moduleRotationalStates,
			maximumNegligibleVectorNorm
		);

		for (SwerveModuleState moduleTranslationalState : moduleTranslationalStates) {
			if (
				!ToleranceMath.isNear(
					swerveTranslationalVelocityMetersPerSecond,
					new Translation2d(moduleTranslationalState.speedMetersPerSecond, moduleTranslationalState.angle),
					minimumSkidRobotToModuleVelocityDifferenceMetersPerSecond
				)
			) {
				return true;
			}
		}
		return false;
	}

	private static SwerveModuleState[] getModuleTranslationalStates(
		SwerveModuleState[] moduleStates,
		SwerveModuleState[] moduleRotationalStates,
		double maximumNegligibleVectorNorm
	) {
		SwerveModuleState[] moduleTranslationalStates = new SwerveModuleState[Math.min(moduleStates.length, moduleRotationalStates.length)];
		for (int i = 0; i < moduleTranslationalStates.length; i++) {
			moduleTranslationalStates[i] = getModuleTranslationalState(moduleStates[i], moduleRotationalStates[i], maximumNegligibleVectorNorm);
		}
		return moduleTranslationalStates;
	}

	private static SwerveModuleState getModuleTranslationalState(
		SwerveModuleState moduleState,
		SwerveModuleState moduleRotationalState,
		double maximumNegligibleVectorNorm
	) {
		Translation2d velocityDifference = new Translation2d(moduleState.speedMetersPerSecond, moduleState.angle)
			.minus(new Translation2d(moduleRotationalState.speedMetersPerSecond, moduleRotationalState.angle));
		return velocityDifference.getNorm() > maximumNegligibleVectorNorm
			? new SwerveModuleState(velocityDifference.getNorm(), velocityDifference.getAngle())
			: new SwerveModuleState();
	}

}
