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
		double[] targetLimitedAccelerationsMetersPerSecondSquared = new double[modules.length];
		for (int i = 0; i < modules.length; i++) {
			double previousVelocity = lastCycleLimitedTargetVelocities[i];
			double requestedVelocityChange = moduleStates[i].speedMetersPerSecond - previousVelocity;

			double scaledTargetVelocity = previousVelocity + requestedVelocityChange * scalingFactor;

			double limitedVelocityMetersPerSecond =
					driveAcceleration.getSlewRateLimiters()[i].calculate(scaledTargetVelocity);

			moduleStates[i].speedMetersPerSecond = limitedVelocityMetersPerSecond;
			targetLimitedAccelerationsMetersPerSecondSquared[i] = cycleTimeSeconds > 0
					? (limitedVelocityMetersPerSecond - previousVelocity) / cycleTimeSeconds
					: 0.0;
			lastCycleLimitedTargetVelocities[i] = limitedVelocityMetersPerSecond;

			modules[i].setTargetState(moduleStates[i], isClosedLoop);
		}
		Logger.recordOutput(logPath + "/AccelerationScalingFactor", scalingFactor);
		Logger.recordOutput(logPath + "/TargetAccelerationMetersPerSecondsSquared", targetLimitedAccelerationsMetersPerSecondSquared);
	}

	private double getAccelerationScalingFactor(SwerveModuleState[] targetModuleStates, DriveAcceleration driveAcceleration, double cycleTimeSeconds) {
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
