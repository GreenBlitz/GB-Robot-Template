package frc.robot.subsystems.swerve.module;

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

	public Module getModule(int index) {
		return modules[index];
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

	public void setTargetStates(SwerveModuleState[] moduleStates, boolean isClosedLoop, DriveAcceleration driveAcceleration) {
		double cycleTimeSeconds = TimeUtil.getLatestCycleTimeSeconds();

		if (cycleTimeSeconds <= 0.0) {
			return;
		}

		if (driveAcceleration != previousDriveAcceleration) {
			driveAcceleration.resetLimiters(
					modules[0].getDriveVelocityMetersPerSecond(),
					modules[1].getDriveVelocityMetersPerSecond(),
					modules[2].getDriveVelocityMetersPerSecond(),
					modules[3].getDriveVelocityMetersPerSecond()
			);

			for (int i = 0; i < modules.length; i++) {
				lastCycleLimitedTargetVelocities[i] = modules[i].getDriveVelocityMetersPerSecond();
			}

			previousDriveAcceleration = driveAcceleration;
		}

		double scalingFactor = getAccelerationScalingFactor(moduleStates, driveAcceleration, cycleTimeSeconds);
		scalingFactor = Math.max(0.0, Math.min(scalingFactor, 1.0));

		double[] targetLimitedAccelerationsMetersPerSecondSquared = new double[modules.length];

		for (int i = 0; i < modules.length; i++) {
			double previousVelocity = lastCycleLimitedTargetVelocities[i];
			double targetVelocity = moduleStates[i].speedMetersPerSecond;

			if (Math.abs(targetVelocity) < WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM) {
				driveAcceleration.getSlewRateLimiter(ModuleUtil.ModulePosition.values()[i]).reset(0.0);
				lastCycleLimitedTargetVelocities[i] = 0.0;
				moduleStates[i].speedMetersPerSecond = 0.0;
				modules[i].setTargetState(moduleStates[i], isClosedLoop);
				continue;
			}

			double requestedVelocityChange = targetVelocity - previousVelocity;

			if (previousVelocity * requestedVelocityChange < 0.0) {
				previousVelocity = modules[i].getDriveVelocityMetersPerSecond();
				driveAcceleration.getSlewRateLimiter(ModuleUtil.ModulePosition.values()[i]).reset(previousVelocity);
				requestedVelocityChange = targetVelocity - previousVelocity;
			}

			double scaledTargetVelocity = previousVelocity + requestedVelocityChange * scalingFactor;

			double limitedVelocity = driveAcceleration
					.getSlewRateLimiter(ModuleUtil.ModulePosition.values()[i])
					.calculate(scaledTargetVelocity);

			lastCycleLimitedTargetVelocities[i] = limitedVelocity;
			moduleStates[i].speedMetersPerSecond = limitedVelocity;

			targetLimitedAccelerationsMetersPerSecondSquared[i] =
					(limitedVelocity - previousVelocity) / cycleTimeSeconds;

			modules[i].setTargetState(moduleStates[i], isClosedLoop);
		}

		Logger.recordOutput(logPath + "/AccelerationScalingFactor", scalingFactor);
		Logger.recordOutput(logPath + "/TargetAccelerationMetersPerSecondsSquared", targetLimitedAccelerationsMetersPerSecondSquared);
	}

	private double getAccelerationScalingFactor(SwerveModuleState[] targetModuleStates, DriveAcceleration driveAcceleration, double cycleTimeSeconds) {
		if (cycleTimeSeconds <= 0 || driveAcceleration == DriveAcceleration.DEFAULT) {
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
			boolean isBraking = previousVelocity * requestedVelocityChange < 0;
			if (isBraking) {
				maxAcceleration *= 1.5;
			}

			double maxVelocityChange = maxAcceleration * cycleTimeSeconds;
			scalingFactor = Math.min(scalingFactor, maxVelocityChange / Math.abs(requestedVelocityChange));
		}

		return scalingFactor;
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
