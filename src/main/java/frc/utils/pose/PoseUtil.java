package frc.utils.pose;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N3;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.ToleranceMath;
import org.ejml.simple.SimpleMatrix;

public class PoseUtil {

	public static boolean isAccelerationDetectingCollision(Translation2d imuAccelerationG, double minimumIMUAccelerationG) {
		return imuAccelerationG.getNorm() >= minimumIMUAccelerationG;
	}

	public static boolean isRobotTilted(Angle2d imuRoll, Angle2d imuPitch, Angle2d minimumTiltIMURoll, Angle2d minimumTiltIMUPitch) {
		return Math.abs(imuRoll.getRadians()) >= minimumTiltIMURoll.getRadians()
			|| Math.abs(imuPitch.getRadians()) >= minimumTiltIMUPitch.getRadians();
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

	private static final Vector<N3> Z_UNIT = VecBuilder.fill(0,0,1);

	public static Twist2d fixOdometryTwistToSlope(Rotation3d imuOrientation, Angle2d imuOffset, Twist2d twist){
		Translation3d offsetedX = new Translation3d(1,0,0).rotateBy(new Rotation3d(imuOffset.toRotation2d()));
		Translation3d offsetedY = new Translation3d(1,0,0).rotateBy(new Rotation3d(imuOffset.toRotation2d()));
		Translation3d xRotated = offsetedX.rotateBy(imuOrientation);
		Translation3d yRotated = offsetedY.rotateBy(imuOrientation);
		double xMult = sinOfAngleBetween(xRotated.toVector(),Z_UNIT);
		double yMult = sinOfAngleBetween(yRotated.toVector(),Z_UNIT);
		return new Twist2d(
				twist.dx*xMult,
				twist.dy*yMult,
				twist.dtheta
		);
	}

	public static double cosOfAngleBetween(Vector<N3> a, Vector<N3> b){
		return a.projection(b).norm()/a.norm();
	}

	public static double sinOfAngleBetween(Vector<N3> a, Vector<N3> b){
		return Math.sqrt(1-Math.pow(cosOfAngleBetween(a,b),2));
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
		Translation2d moduleTranslationalVelocity = new Translation2d(moduleState.speedMetersPerSecond, moduleState.angle)
			.minus(new Translation2d(moduleRotationalState.speedMetersPerSecond, moduleRotationalState.angle));
		return moduleTranslationalVelocity.getNorm() > maximumNegligibleVectorNorm
			? new SwerveModuleState(moduleTranslationalVelocity.getNorm(), moduleTranslationalVelocity.getAngle())
			: new SwerveModuleState();
	}

}
