package frc.robot.statemachine;

import edu.wpi.first.math.geometry.Pose2d;
import frc.constants.MathConstants;
import frc.utils.angle2d.Angle2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.Interpolator;
import edu.wpi.first.math.interpolation.InverseInterpolator;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.constants.field.Field;
import frc.robot.statemachine.shooterstatehandler.ShootingParams;
import frc.robot.subsystems.constants.hood.HoodConstants;
import frc.robot.subsystems.constants.turret.TurretConstants;
import frc.utils.InterpolationMap;
import org.littletonrobotics.junction.Logger;

import java.util.function.Function;

public class ShootingCalculations {

	private static final String LOG_PATH = "ShootingCalculations";
	private static ShootingParams shootingParams = new ShootingParams(
		new Angle2d(),
		HoodConstants.MINIMUM_POSITION,
		TurretConstants.MIN_POSITION,
		new Angle2d(),
		new Translation2d(),
		Field.getHubMiddle()
	);

	public static ShootingParams getShootingParams() {
		return shootingParams;
	}

	private static ShootingParams calculateShootingParams(
		Pose2d robotPose,
		ChassisSpeeds fieldRelativeSpeeds,
		Angle2d imuYawAngularVelocity,
		InterpolationMap<Double, Angle2d> hoodInterpolation,
		InterpolationMap<Double, Angle2d> flywheelInterpolation,
		Translation2d targetTranslation,
		Function<Translation2d, Double> distanceCalculator,
		InterpolationMap<Double, Double> distanceToFlightTime
	) {
		// Calculate distance from turret to target
		Translation2d fieldRelativeTurretTranslation = getFieldRelativeTurretPosition(robotPose);
		double distanceFromTurretToTargetMeters = targetTranslation.getDistance(fieldRelativeTurretTranslation);
		// Split Robot's Speeds
		Translation2d robotTranslationalVelocity = new Translation2d(
			fieldRelativeSpeeds.vxMetersPerSecond,
			fieldRelativeSpeeds.vyMetersPerSecond
		);

		// Turret Field Relative Velocity
		Translation2d turretTangentialVelocity = TurretConstants.TURRET_POSITION_RELATIVE_TO_ROBOT.toTranslation2d()
			.rotateBy(MathConstants.COUNTER_CLOCKWISE_90DEG.toRotation2d())
			.times(imuYawAngularVelocity.getRadians())
			.rotateBy(robotPose.getRotation());
		Translation2d turretFieldRelativeVelocity = robotTranslationalVelocity.plus(turretTangentialVelocity);

		Translation2d turretPredictedPose = getPredictedTurretPose(
			fieldRelativeTurretTranslation,
			turretFieldRelativeVelocity,
			distanceFromTurretToTargetMeters,
			distanceToFlightTime
		);

		Angle2d predictedAngleToTarget = Angle2d.fromRotation2d(targetTranslation.minus(turretPredictedPose).getAngle());
		double distanceFromTurretPredictedPoseToTarget = distanceCalculator.apply(turretPredictedPose);

		// Turret FeedForward
		Translation2d targetRelativeTurretVelocity = turretFieldRelativeVelocity.rotateBy(predictedAngleToTarget.unaryMinus().toRotation2d());
		Angle2d targetTurretVelocityCausedByTranslation = Angle2d
			.fromRadians(-targetRelativeTurretVelocity.getY() / distanceFromTurretPredictedPoseToTarget);
		Angle2d turretTargetVelocityRPS = Angle2d
			.fromRadians(targetTurretVelocityCausedByTranslation.getRadians() - imuYawAngularVelocity.getRadians());

		Angle2d turretTargetPosition = predictedAngleToTarget.minusWrapped(Angle2d.fromRotation2d(robotPose.getRotation()));
		Angle2d hoodTargetPosition = hoodInterpolation.get(distanceFromTurretPredictedPoseToTarget);
		Angle2d flywheelTargetRPS = flywheelInterpolation.get(distanceFromTurretPredictedPoseToTarget);

		Logger.recordOutput(LOG_PATH + "/turretFieldRelativePose", new Pose2d(fieldRelativeTurretTranslation, new Angle2d().toRotation2d()));
		Logger.recordOutput(LOG_PATH + "/turretTarget", turretTargetPosition);
		Logger.recordOutput(LOG_PATH + "/turretTargetVelocityRPS", turretTargetVelocityRPS);
		Logger.recordOutput(LOG_PATH + "/hoodTarget", hoodTargetPosition);
		Logger.recordOutput(LOG_PATH + "/flywheelTarget", flywheelTargetRPS);
		Logger.recordOutput(LOG_PATH + "/distanceFromTarget", distanceFromTurretToTargetMeters);
		Logger.recordOutput(LOG_PATH + "/distanceFromTargetPredict", distanceFromTurretPredictedPoseToTarget);
		Logger.recordOutput(LOG_PATH + "/ShootingTarget", new Pose2d(targetTranslation, new Angle2d().toRotation2d()));
		Logger.recordOutput(LOG_PATH + "/predictedTurretPose", new Pose2d(turretPredictedPose, new Angle2d().toRotation2d()));

		return new ShootingParams(
			flywheelTargetRPS,
			hoodTargetPosition,
			turretTargetPosition,
			turretTargetVelocityRPS,
			turretPredictedPose,
			targetTranslation
		);
	}

	private static ShootingParams calculateScoringParams(Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Angle2d imuYawAngularVelocity) {
		return calculateShootingParams(
			robotPose,
			fieldRelativeSpeeds,
			imuYawAngularVelocity,
			HOOD_SCORING_INTERPOLATION_MAP,
			FLYWHEEL_SCORING_INTERPOLATION_MAP,
			Field.getHubMiddle(),
			ShootingCalculations::getDistanceFromHub,
			SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP
		);
	}

	private static ShootingParams calculatePassingParams(Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Angle2d imuYawAngularVelocity) {
		return calculateShootingParams(
			robotPose,
			fieldRelativeSpeeds,
			imuYawAngularVelocity,
			HOOD_PASSING_INTERPOLATION_MAP,
			FLYWHEEL_PASSING_INTERPOLATION_MAP,
			getOptimalPassingPosition(getFieldRelativeTurretPosition(robotPose)),
			ShootingCalculations::getDistanceFromPassingTarget,
			PASSING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP
		);
	}

	private static Translation2d getPredictedTurretPoseByFlightTime(
		Translation2d turretPose,
		Translation2d turretVelocities,
		double ballFlightTime
	) {
		double turretPosePredictionX = turretPose.getX() + (turretVelocities.getX() * ballFlightTime);
		double turretPosePredictionY = turretPose.getY() + (turretVelocities.getY() * ballFlightTime);

		return new Translation2d(turretPosePredictionX, turretPosePredictionY);
	}

	private static Translation2d getPredictedTurretPose(
		Translation2d turretPose,
		Translation2d turretVelocities,
		double distanceFromTargetMeters,
		InterpolationMap<Double, Double> distanceToFlightTime

	) {
		Translation2d predictedTurretPose = turretPose;
		double ballFlightTime = distanceToFlightTime.get(distanceFromTargetMeters);

		for (int i = 0; i < StateMachineConstants.MAX_TIMES_TO_CALCULATE_PREDICTED_TURRET_POSE_BY_FLIGHT_TIME; i++) {
			predictedTurretPose = getPredictedTurretPoseByFlightTime(turretPose, turretVelocities, ballFlightTime);
			double newBallFlightTime = distanceToFlightTime.get(ShootingCalculations.getDistanceFromHub(predictedTurretPose));

			if (
				Math.abs(newBallFlightTime - ballFlightTime)
					<= StateMachineConstants.MIN_DIFFERENCE_BETWEEN_FLIGHT_TIMES_TO_STOP_CALCULATIONS_SECONDS
			) {
				Logger.recordOutput(LOG_PATH + "/estimatedBallFlightTime", ballFlightTime);
				return predictedTurretPose;
			}
			ballFlightTime = newBallFlightTime;
		}

		Logger.recordOutput(LOG_PATH + "/estimatedBallFlightTime", ballFlightTime);
		return predictedTurretPose;
	}

	public static Translation2d getFieldRelativeTurretPosition(Pose2d robotPose) {
		Translation2d turretPositionRelativeToRobotRelativeToField = TurretConstants.TURRET_POSITION_RELATIVE_TO_ROBOT.toTranslation2d()
			.rotateBy(robotPose.getRotation());
		return new Translation2d(
			robotPose.getX() + turretPositionRelativeToRobotRelativeToField.getX(),
			robotPose.getY() + turretPositionRelativeToRobotRelativeToField.getY()
		);
	}

	public static double getDistanceFromHub(Translation2d pose) {
		return Field.getHubMiddle().getDistance(pose);
	}

	public static double getDistanceFromPassingTarget(Translation2d pose) {
		return getOptimalPassingPosition(pose).getDistance(pose);
	}

	public static Translation2d getOptimalPassingPosition(Translation2d turretTranslation) {
		if (Field.getAllianceRelative(turretTranslation).getY() > Field.WIDTH_METERS / 2) {
			return StateMachineConstants.getDepotPresetPassingTarget();
		}
		return StateMachineConstants.getOutpostPresetPassingTarget();
	}

	private static final InterpolationMap<Double, Angle2d> HOOD_SCORING_INTERPOLATION_MAP = new InterpolationMap<Double, Angle2d>(
		InverseInterpolator.forDouble(),
		InterpolationMap.interpolatorForAngle2d()
	);

	private static final InterpolationMap<Double, Angle2d> FLYWHEEL_SCORING_INTERPOLATION_MAP = new InterpolationMap<Double, Angle2d>(
		InverseInterpolator.forDouble(),
		InterpolationMap.interpolatorForAngle2d()
	);

	private static final InterpolationMap<Double, Angle2d> HOOD_PASSING_INTERPOLATION_MAP = new InterpolationMap<Double, Angle2d>(
		InverseInterpolator.forDouble(),
		InterpolationMap.interpolatorForAngle2d()
	);

	private static final InterpolationMap<Double, Angle2d> FLYWHEEL_PASSING_INTERPOLATION_MAP = new InterpolationMap<Double, Angle2d>(
		InverseInterpolator.forDouble(),
		InterpolationMap.interpolatorForAngle2d()
	);

	private static final InterpolationMap<Double, Double> SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP = new InterpolationMap<Double, Double>(
		InverseInterpolator.forDouble(),
		Interpolator.forDouble()
	);

	private static final InterpolationMap<Double, Double> PASSING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP = new InterpolationMap<Double, Double>(
		InverseInterpolator.forDouble(),
		Interpolator.forDouble()
	);

	public static final InterpolationMap<Double, Double> PASSING_POSITION_INTERPOLATION_MAP = calculatePassingInterpolationMap();

	public static double getDistanceToBallFlightTime(double distanceFromHubMeters) {
		return SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.get(distanceFromHubMeters);
	}

	static {
		HOOD_SCORING_INTERPOLATION_MAP.put(0.0, Angle2d.fromDegrees(27.6));
		HOOD_SCORING_INTERPOLATION_MAP.put(1.5, Angle2d.fromDegrees(27));
		HOOD_SCORING_INTERPOLATION_MAP.put(3.43, Angle2d.fromDegrees(43));
		HOOD_SCORING_INTERPOLATION_MAP.put(4.5, Angle2d.fromDegrees(43));
		HOOD_SCORING_INTERPOLATION_MAP.put(7.13, Angle2d.fromDegrees(54.9));

		FLYWHEEL_SCORING_INTERPOLATION_MAP.put(0.0, Angle2d.fromDegrees(-2000.0));
		FLYWHEEL_SCORING_INTERPOLATION_MAP.put(1.5, Angle2d.fromDegrees(16750));
		FLYWHEEL_SCORING_INTERPOLATION_MAP.put(3.43, Angle2d.fromDegrees(20500));
		FLYWHEEL_SCORING_INTERPOLATION_MAP.put(4.5, Angle2d.fromDegrees(21700));
		FLYWHEEL_SCORING_INTERPOLATION_MAP.put(7.13, Angle2d.fromDegrees(28550));

		HOOD_PASSING_INTERPOLATION_MAP.put(0.0, Angle2d.fromDegrees(54));
		HOOD_PASSING_INTERPOLATION_MAP.put(8.5, Angle2d.fromDegrees(54.5));
		HOOD_PASSING_INTERPOLATION_MAP.put(15.0, Angle2d.fromDegrees(45.0));

		FLYWHEEL_PASSING_INTERPOLATION_MAP.put(4.0, Angle2d.fromDegrees(18000));
		FLYWHEEL_PASSING_INTERPOLATION_MAP.put(8.5, Angle2d.fromDegrees(25000));
		FLYWHEEL_PASSING_INTERPOLATION_MAP.put(15.0, Angle2d.fromDegrees(50000));

		SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(0.0, 2.0);
		SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(1.19, 0.9125);
		SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(2.02, 0.8575);
		SCORING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(7.0, 1.2);

		PASSING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(0.0, 2.0);
		PASSING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(1.19, 0.9125);
		PASSING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(2.02, 0.8575);
		PASSING_DISTANCE_TO_BALL_FLIGHT_TIME_INTERPOLATION_MAP.put(7.0, 1.2);
	}

	private static Translation2d findPassingTrianglePoint(Translation2d target, Translation2d hubNeutralCorner) {
		double m = (target.getY() - hubNeutralCorner.getY()) / (target.getX() - hubNeutralCorner.getX());
		double b = target.getY() - m * target.getX();
		double x = ((Field.WIDTH_METERS / 2) - b) / m;

		return new Translation2d(x + StateMachineConstants.PASSING_NEAR_HUB_SAFETY_BUFFER_METERS, Field.WIDTH_METERS / 2);
	}

	private static InterpolationMap<Double, Double> calculatePassingInterpolationMap() {
		InterpolationMap<Double, Double> interpolationMap = new InterpolationMap<>(InverseInterpolator.forDouble(), Interpolator.forDouble());

		Translation2d depotTarget = StateMachineConstants.DEPOT_PRESET_PASSING_TARGET;
		Translation2d outpostTarget = StateMachineConstants.OUTPOST_PRESET_PASSING_TARGET;

		Translation2d point = findPassingTrianglePoint(depotTarget, Field.FAR_LEFT_HUB_CORNER);

		interpolationMap.put(depotTarget.getY(), depotTarget.getX());
		interpolationMap.put(outpostTarget.getY(), outpostTarget.getX());
		interpolationMap.put(point.getY(), point.getX());

		return interpolationMap;
	}

	public static void updateShootingParams(Pose2d robotPose, ChassisSpeeds speedsFieldRelative, Angle2d imuYawAngularVelocity) {
		if (ShootingChecks.isInAllianceZone(robotPose.getTranslation())) {
			shootingParams = calculateScoringParams(robotPose, speedsFieldRelative, imuYawAngularVelocity);
		} else {
			shootingParams = calculatePassingParams(robotPose, speedsFieldRelative, imuYawAngularVelocity);
		}
	}

}
