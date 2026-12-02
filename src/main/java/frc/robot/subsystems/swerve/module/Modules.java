package frc.robot.subsystems.swerve.module;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.robot.subsystems.swerve.states.DriveAcceleration;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;

public class Modules {

	private final Module[] modules;
	private final String logPath;
	private DriveAcceleration previousDriveAcceleration = DriveAcceleration.DEFAULT;
	private final double[] lastCycleLimitedTargetVelocities;

	public Modules(String logPath, Module... modules) {
		this.logPath = logPath + ModuleConstants.MODULES_LOG_PATH_ADDITION;
		this.modules = modules;
		this.lastCycleLimitedTargetVelocities = new double[modules.length];
	}

	public Module getModule(ModuleUtil.ModulePosition modulePosition) {
		return modules[modulePosition.getIndex()];
	}


	public void updateInputs() {
		for (Module currentModule : modules) {
			currentModule.updateInputs();
		}
		Logger.recordOutput(logPath + "/CurrentStates", getCurrentStates());
		Logger.recordOutput(logPath + "/TargetStates", getTargetStates());
	}


	public void resetModulesAngleByEncoder() {
		for (Module module : modules) {
			module.resetSteerByEncoder();
		}
	}

	public void setBrake(boolean brake) {
		for (Module currentModule : modules) {
			currentModule.setBrake(brake);
		}
	}


	public void pointWheels(Rotation2d targetSteerPosition, boolean optimize) {
		for (Module module : modules) {
			module.pointSteer(targetSteerPosition, optimize);
		}
	}

	public void pointWheelsInCircle() {
		Arrays.stream(modules).forEach(Module::pointInCircle);
	}

	public void pointWheelsInX() {
		Arrays.stream(modules).forEach(Module::pointToCenter);
	}


	public void stop() {
		for (Module currentModule : modules) {
			currentModule.stop();
		}
	}

	public void setSteersVoltage(double voltage) {
		for (Module module : modules) {
			module.setSteerVoltage(voltage);
		}
	}

	public void setDrivesCurrent(double current) {
		for (Module module : modules) {
			module.setDriveCurrent(current);
		}
	}

	public void setDrivesVoltage(double voltage) {
		for (Module module : modules) {
			module.setDriveVoltage(voltage);
		}
	}

	public double[] calculateTargetLimitedVelocity(SwerveModuleState[] moduleStates, DriveAcceleration driveAcceleration) {
		double cycleTimeSeconds = TimeUtil.getLatestCycleTimeSeconds();

		syncIfDriveAccelerationChanged(driveAcceleration);

		double scalingFactor = getAccelerationScalingFactor(moduleStates, driveAcceleration, cycleTimeSeconds);
		double[] limitedVelocities = new double[modules.length];
		double[] accelerations = new double[modules.length];

		for (int i = 0; i < modules.length; i++) {
			double targetVelocity = moduleStates[i].speedMetersPerSecond;
			double startVelocity = resyncIfBraking(i, targetVelocity, driveAcceleration);
			double limitedVelocity = limitVelocity(i, startVelocity, targetVelocity, scalingFactor, driveAcceleration);

			limitedVelocities[i] = limitedVelocity;
			accelerations[i] = calculateAcceleration(startVelocity, limitedVelocity, cycleTimeSeconds);
			lastCycleLimitedTargetVelocities[i] = limitedVelocity;
		}

		Logger.recordOutput(logPath + "/AccelerationScalingFactor", scalingFactor);
		Logger.recordOutput(logPath + "/TargetAccelerationMetersPerSecondsSquared", accelerations);

		return limitedVelocities;
	}

	public void setTargetStates(SwerveModuleState[] moduleStates, boolean isClosedLoop, DriveAcceleration driveAcceleration) {
		double[] limitedVelocities = calculateTargetLimitedVelocity(moduleStates, driveAcceleration);

		for (int i = 0; i < modules.length; i++) {
			moduleStates[i].speedMetersPerSecond = limitedVelocities[i];
			modules[i].setTargetState(moduleStates[i], isClosedLoop);
		}
	}

	private void syncIfDriveAccelerationChanged(DriveAcceleration driveAcceleration) {
		if (driveAcceleration == previousDriveAcceleration) {
			return;
		}
		double[] measuredVelocities = getMeasuredVelocities();
		driveAcceleration.resetLimiters(measuredVelocities);
		previousDriveAcceleration = driveAcceleration;
	}

	private double getAccelerationScalingFactor(
		SwerveModuleState[] targetModuleStates,
		DriveAcceleration driveAcceleration,
		double cycleTimeSeconds
	) {
		if (cycleTimeSeconds <= 0) {
			return 1.0;
		}

		double scalingFactor = 1.0;
		for (int i = 0; i < modules.length; i++) {
			double previousVelocity = lastCycleLimitedTargetVelocities[i];
			double requestedVelocityChange = targetModuleStates[i].speedMetersPerSecond - previousVelocity;

			if (Math.abs(requestedVelocityChange) <= WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM) {
				continue;
			}

			double maxAcceleration = Math.abs(driveAcceleration.getMaxAccelerationMetersPerSecondSquared(i));
			if (isBraking(previousVelocity, requestedVelocityChange)) {
				maxAcceleration *= 1.5;
			}

			double maxVelocityChange = maxAcceleration * cycleTimeSeconds;
			scalingFactor = Math.min(scalingFactor, maxVelocityChange / Math.abs(requestedVelocityChange));
		}

		return Math.max(0.0, Math.min(scalingFactor, 1.0));
	}

	private double resyncIfBraking(int index, double targetVelocity, DriveAcceleration driveAcceleration) {
		double previousVelocity = lastCycleLimitedTargetVelocities[index];

		if (isNegligible(targetVelocity) || !isBraking(previousVelocity, targetVelocity - previousVelocity)) {
			return previousVelocity;
		}

		double measuredVelocity = modules[index].getDriveVelocityMetersPerSecond();
		driveAcceleration.getSlewRateLimiters()[index].reset(measuredVelocity);
		return measuredVelocity;
	}

	private double limitVelocity(
		int index,
		double startVelocity,
		double targetVelocity,
		double scalingFactor,
		DriveAcceleration driveAcceleration
	) {
		SlewRateLimiter limiter = driveAcceleration.getSlewRateLimiters()[index];

		if (isNegligible(targetVelocity)) {
			limiter.reset(0.0);
			return 0.0;
		}

		double scaledTargetVelocity = startVelocity + (targetVelocity - startVelocity) * scalingFactor;
		return limiter.calculate(scaledTargetVelocity);
	}

	private double calculateAcceleration(double startVelocity, double endVelocity, double cycleTimeSeconds) {
		return cycleTimeSeconds > 0.0 ? (endVelocity - startVelocity) / cycleTimeSeconds : 0.0;
	}

	private double[] getMeasuredVelocities() {
		double[] velocities = new double[modules.length];
		for (int i = 0; i < modules.length; i++) {
			velocities[i] = modules[i].getDriveVelocityMetersPerSecond();
		}
		return velocities;
	}

	private boolean isBraking(double currentVelocity, double requestedVelocityChange) {
		return currentVelocity * requestedVelocityChange < 0.0;
	}

	private boolean isNegligible(double velocity) {
		return Math.abs(velocity) < WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM;
	}

	public Translation2d[] getModulePositionsFromCenterMeters() {
		return Arrays.stream(modules).map(Module::getPositionFromCenterMeters).toArray(Translation2d[]::new);
	}

	public int getNumberOfOdometrySamples() {
		int numberOfOdometrySamples = modules[0].getNumberOfOdometrySamples();
		for (int i = 1; i < modules.length; i++) {
			numberOfOdometrySamples = Math.min(numberOfOdometrySamples, modules[i].getNumberOfOdometrySamples());
		}
		return numberOfOdometrySamples;
	}

	public SwerveModuleState[] getTargetStates() {
		return Arrays.stream(modules).map(Module::getTargetState).toArray(SwerveModuleState[]::new);
	}

	public SwerveModuleState[] getCurrentStates() {
		return Arrays.stream(modules).map(Module::getCurrentState).toArray(SwerveModuleState[]::new);
	}

	public Rotation2d[] getDrivesPositions() {
		return Arrays.stream(modules).map(Module::getDrivePosition).toArray(Rotation2d[]::new);
	}

	public SwerveModulePosition[] getWheelPositions(int odometrySampleIndex) {
		SwerveModulePosition[] swerveModulePositions = new SwerveModulePosition[modules.length];
		for (int i = 0; i < modules.length; i++) {
			swerveModulePositions[i] = modules[i].getOdometryPosition(odometrySampleIndex);
		}
		return swerveModulePositions;
	}


	public boolean isAtTargetVelocities(double speedToleranceMetersPerSecond) {
		for (Module module : modules) {
			if (!module.isAtTargetVelocity(speedToleranceMetersPerSecond)) {
				return false;
			}
		}
		return true;
	}

	public boolean isSteerAtTargetPositions(Rotation2d steerPositionTolerance, Rotation2d steerVelocityPerSecondDeadband) {
		for (Module module : modules) {
			if (!module.isSteerAtTargetPosition(steerPositionTolerance, steerVelocityPerSecondDeadband)) {
				return false;
			}
		}
		return true;
	}

	public boolean isAtTargetStates(
		Rotation2d steerPositionTolerance,
		Rotation2d steerVelocityPerSecondDeadband,
		double speedToleranceMetersPerSecond
	) {
		return isSteerAtTargetPositions(steerPositionTolerance, steerVelocityPerSecondDeadband)
			&& isAtTargetVelocities(speedToleranceMetersPerSecond);
	}

}
