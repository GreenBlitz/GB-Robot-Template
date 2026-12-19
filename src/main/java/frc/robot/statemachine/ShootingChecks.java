package frc.robot.statemachine;

import edu.wpi.first.math.MathUtil;
import frc.utils.angle2d.Angle2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.constants.field.Field;
import frc.robot.Robot;
import frc.robot.statemachine.shooterstatehandler.ShooterConstants;
import frc.utils.HubUtil;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import static edu.wpi.first.math.MathUtil.isNear;

public class ShootingChecks {

	private static final String shootingChecksLogPath = "ShootingChecks";

	public static boolean isInAllianceZone(Translation2d position) {
		boolean isPositionInAllianceZone = Field.getAllianceRelative(position).getX() <= Field.HUB_MIDDLE.getX();
		Logger.recordOutput(shootingChecksLogPath + "/IsInAllianceZone", isPositionInAllianceZone);
		return isPositionInAllianceZone;
	}

	public static boolean isBehindHubs(Translation2d turretTranslation) {
		return turretTranslation.getY() < Field.MAX_HUB_Y_VALUE && turretTranslation.getY() > Field.MIN_HUB_Y_VALUE;
	}

	public static boolean isFarEnoughBehindHub(Translation2d turretTranslation) {
		Translation2d allianceRelativeTurretTranslation = Field.getAllianceRelative(turretTranslation);
		boolean isFarEnoughBehindOurHub = allianceRelativeTurretTranslation.getX()
			> ShootingCalculations.PASSING_POSITION_INTERPOLATION_MAP.get(allianceRelativeTurretTranslation.getY());
		Logger.recordOutput(shootingChecksLogPath + "/IsFarEnoughBehindOurHub", isFarEnoughBehindOurHub);
		return isFarEnoughBehindOurHub;
	}

	private static boolean isWithinDistance(
		Translation2d robotPosition,
		double maxShootingDistanceFromTargetMeters,
		Translation2d targetTranslation,
		String logPath
	) {
		boolean isWithinDistance = robotPosition.getDistance(targetTranslation) <= maxShootingDistanceFromTargetMeters;
		Logger.recordOutput(logPath + "/IsInDistance", isWithinDistance);
		return isWithinDistance;
	}

	private static boolean isTurretAtTargetPosition(
		Angle2d turretPosition,
		Angle2d targetTurretPosition,
		Angle2d turretTolerance,
		String logPath
	) {
		boolean isTurretAtPosition = MathUtil
			.isNear(targetTurretPosition.getDegrees(), turretPosition.getDegrees(), turretTolerance.getDegrees());
		Logger.recordOutput(logPath + "/IsTurretAtPosition", isTurretAtPosition);
		return isTurretAtPosition;
	}

	private static boolean isFlywheelAtVelocity(
		Angle2d flywheelVelocityAPS,
		Angle2d targetFlywheelVelocityAPS,
		Angle2d flywheelVelocityToleranceAPS,
		String logPath
	) {
		boolean isFlywheelAtVelocity = isNear(
			targetFlywheelVelocityAPS.getDegrees(),
			flywheelVelocityAPS.getDegrees(),
			flywheelVelocityToleranceAPS.getDegrees()
		);
		Logger.recordOutput(logPath + "/IsFlywheelAtVelocity", isFlywheelAtVelocity);
		return isFlywheelAtVelocity;
	}

	private static boolean isHoodAtPosition(Angle2d hoodPosition, Angle2d targetHoodPosition, Angle2d hoodTolerance, String logPath) {
		boolean isHoodAtPosition = MathUtil.isNear(targetHoodPosition.getDegrees(), hoodPosition.getDegrees(), hoodTolerance.getDegrees());
		Logger.recordOutput(logPath + "/IsHoodAtPosition", isHoodAtPosition);
		return isHoodAtPosition;
	}

	private static boolean isReadyToShoot(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		Angle2d turretTolerance,
		double maxShootingDistanceFromTargetMeters,
		Translation2d targetTranslation,
		String actionLogPath
	) {
		Translation2d predictedTurretPosition = ShootingCalculations.getShootingParams().predictedTurretPoseWhenBallLands();
		String logPath = shootingChecksLogPath + "/IsReadyTo" + actionLogPath;

		boolean isAtTurretAtTarget = isTurretAtTargetPosition(
			robot.getTurret().getPosition(),
			ShootingCalculations.getShootingParams().targetTurretPosition(),
			turretTolerance,
			logPath
		);

		boolean isFlywheelReadyToShoot = isFlywheelAtVelocity(
			robot.getFlyWheel().getVelocity(),
			ShootingCalculations.getShootingParams().targetFlywheelVelocityAPS(),
			flywheelVelocityToleranceAPS,
			logPath
		);

		boolean isHoodAtPosition = isHoodAtPosition(
			robot.getHood().getPosition(),
			ShootingCalculations.getShootingParams().targetHoodPosition(),
			hoodPositionTolerance,
			logPath
		);

		boolean isTurretWithinDistance = isWithinDistance(
			predictedTurretPosition,
			maxShootingDistanceFromTargetMeters,
			targetTranslation,
			logPath
		);

		boolean isReadyToShoot = isAtTurretAtTarget && isFlywheelReadyToShoot && isHoodAtPosition && isTurretWithinDistance
		/* && isPoseReliable */;
		Logger.recordOutput(shootingChecksLogPath + "/IsReadyToShoot", isReadyToShoot);

		return isReadyToShoot;
	}

	private static boolean canContinueShooting(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		Angle2d turretTolerance,
		double maxShootingDistanceFromTargetMeters,
		Translation2d target,
		String actionLogPath
	) {
		Translation2d predictedTurretPosition = ShootingCalculations.getShootingParams().predictedTurretPoseWhenBallLands();
		String logPath = shootingChecksLogPath + "/CanContinue" + actionLogPath;

		boolean isAtTurretAtTarget = isTurretAtTargetPosition(
			robot.getTurret().getPosition(),
			ShootingCalculations.getShootingParams().targetTurretPosition(),
			turretTolerance,
			logPath
		);

		boolean isFlywheelReadyToShoot = isFlywheelAtVelocity(
			robot.getFlyWheel().getVelocity(),
			ShootingCalculations.getShootingParams().targetFlywheelVelocityAPS(),
			flywheelVelocityToleranceAPS,
			logPath
		);

		boolean isHoodAtPosition = isHoodAtPosition(
			robot.getHood().getPosition(),
			ShootingCalculations.getShootingParams().targetHoodPosition(),
			hoodPositionTolerance,
			logPath
		);
		boolean isTurretWithinDistance = isWithinDistance(predictedTurretPosition, maxShootingDistanceFromTargetMeters, target, logPath);

		boolean canContinueShooting = isAtTurretAtTarget
			&& isFlywheelReadyToShoot
			&& isHoodAtPosition
			&& isTurretWithinDistance /* && isPoseReliable */;
		Logger.recordOutput(shootingChecksLogPath + "/CanContinueShooting", canContinueShooting);

		return canContinueShooting;
	}

	public static boolean calibrationIsReadyToShoot(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		String actionLogPath
	) {
		String logPath = shootingChecksLogPath + "/CalibrationIsReadyTo" + actionLogPath;

		boolean isFlywheelReadyToShoot = isFlywheelAtVelocity(
			robot.getFlyWheel().getVelocity(),
			ShooterConstants.flywheelCalibrationRotations.get(),
			flywheelVelocityToleranceAPS,
			logPath
		);

		boolean isHoodAtPosition = isHoodAtPosition(
			robot.getHood().getPosition(),
			ShooterConstants.hoodCalibrationAngle.get(),
			hoodPositionTolerance,
			logPath
		);

		return isFlywheelReadyToShoot && isHoodAtPosition;
	}

	public static boolean calibrationCanContinueShooting(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		String actionLogPath
	) {
		String logPath = shootingChecksLogPath + "/CalibrationCanContinue" + actionLogPath;

		boolean isFlywheelReadyToShoot = isFlywheelAtVelocity(
			robot.getFlyWheel().getVelocity(),
			ShooterConstants.flywheelCalibrationRotations.get(),
			flywheelVelocityToleranceAPS,
			logPath
		);

		boolean isHoodAtPosition = isHoodAtPosition(
			robot.getHood().getPosition(),
			ShooterConstants.hoodCalibrationAngle.get(),
			hoodPositionTolerance,
			logPath
		);

		return isFlywheelReadyToShoot && isHoodAtPosition;
	}

	public static boolean isReadyToScore(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		Angle2d turretTolerance,
		double maxShootingDistanceFromTargetMeters
	) {
		boolean isReadyToShoot = isReadyToShoot(
			robot,
			flywheelVelocityToleranceAPS,
			hoodPositionTolerance,
			turretTolerance,
			maxShootingDistanceFromTargetMeters,
			Field.getHubMiddle(),
			"Score"
		);
		boolean isOurHubReadyToStartShooting = isOurHubReadyToStartShooting(
			ShootingCalculations.getDistanceFromHub(ShootingCalculations.getShootingParams().predictedTurretPoseWhenBallLands())
		);
		boolean isInAllianceZone = isInAllianceZone(robot.getPoseEstimator().getEstimatedPose().getTranslation());

		boolean isReadyToScore = isReadyToShoot && isOurHubReadyToStartShooting && isInAllianceZone;
		Logger.recordOutput(shootingChecksLogPath + "isReadyToScore", isReadyToScore);

		return isReadyToScore;
	}

	public static boolean isReadyToPass(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		Angle2d turretTolerance,
		double maxShootingDistanceFromTargetMeters
	) {
		boolean isReadyToShoot = isReadyToShoot(
			robot,
			flywheelVelocityToleranceAPS,
			hoodPositionTolerance,
			turretTolerance,
			maxShootingDistanceFromTargetMeters,
			ShootingCalculations.getShootingParams().targetLandingPosition(),
			"Pass"
		);
		boolean isInPositionForPassing = isFarEnoughBehindHub(
			ShootingCalculations.getFieldRelativeTurretPosition(robot.getPoseEstimator().getEstimatedPose())
		);

		boolean isReadyToPass = isReadyToShoot && isInPositionForPassing;
		Logger.recordOutput(shootingChecksLogPath + "/IsReadyToPass", isReadyToPass);

		return isReadyToPass;
	}

	public static boolean canContinueScoring(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		Angle2d turretTolerance,
		double maxShootingDistanceFromTargetMeters
	) {
		boolean canContinueShooting = canContinueShooting(
			robot,
			flywheelVelocityToleranceAPS,
			hoodPositionTolerance,
			turretTolerance,
			maxShootingDistanceFromTargetMeters,
			Field.getHubMiddle(),
			"Scoring"
		);

		boolean isOurHubReadyToStartShooting = isOurHubReadyToStartShooting(
			ShootingCalculations.getDistanceFromHub(ShootingCalculations.getShootingParams().predictedTurretPoseWhenBallLands())
		);

		boolean isInAllianceZone = isInAllianceZone(robot.getPoseEstimator().getEstimatedPose().getTranslation());

		boolean canContinueScoring = canContinueShooting && isOurHubReadyToStartShooting && isInAllianceZone;
		Logger.recordOutput(shootingChecksLogPath + "/CanContinueScoring", canContinueScoring);

		return canContinueScoring;
	}

	public static boolean canContinuePassing(
		Robot robot,
		Angle2d flywheelVelocityToleranceAPS,
		Angle2d hoodPositionTolerance,
		Angle2d headingTolerance,
		double maxShootingDistanceFromTargetMeters
	) {
		boolean canContinueShooting = canContinueShooting(
			robot,
			flywheelVelocityToleranceAPS,
			hoodPositionTolerance,
			headingTolerance,
			maxShootingDistanceFromTargetMeters,
			ShootingCalculations.getShootingParams().targetLandingPosition(),
			"Passing"
		);
		boolean isInPositionForPassing = isFarEnoughBehindHub(robot.getPoseEstimator().getEstimatedPose().getTranslation());

		boolean canContinuePassing = canContinueShooting && isInPositionForPassing;
		Logger.recordOutput(shootingChecksLogPath + "/CanContinuePassing", canContinuePassing);

		return canContinuePassing;
	}

	public static boolean isOurHubReadyToStartShooting(double distanceFromHubMeters) {
		boolean isOurHubReadyToStartShooting = HubUtil
			.isOurHubActive(TimeUtil.getTimeSinceTeleopInitSeconds() + ShootingCalculations.getDistanceToBallFlightTime(distanceFromHubMeters));
		Logger.recordOutput(shootingChecksLogPath + "/IsOurHubActiveToShoot", isOurHubReadyToStartShooting);
		return true || isOurHubReadyToStartShooting; // todo...
	}

}
