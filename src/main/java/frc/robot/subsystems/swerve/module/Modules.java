package frc.robot.subsystems.swerve.module;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.robot.subsystems.swerve.factories.constants.RealSwerveConstants;
import frc.robot.subsystems.swerve.states.DriveAcceleration;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;

public class Modules {

	private final Module[] modules;
	private final String logPath;
	private DriveAcceleration previousDriveAcceleration;
	private final Translation2d[] lastCycleLimitedTargetVelocitiesMetersPerSecond;

	public Modules(String logPath, Module... modules) {
		this.logPath = logPath + ModuleConstants.MODULES_LOG_PATH_ADDITION;
		this.modules = modules;
		this.lastCycleLimitedTargetVelocitiesMetersPerSecond = new Translation2d[modules.length];
	}

	public Module getModule(ModuleUtil.ModulePosition modulePosition) {
		return modules[modulePosition.getIndex()];
	}

	public Module getModule(int moduleIndex) {
		return modules[moduleIndex];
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

	private void resetTargetVelocitiesMetersPerSecond() {
		for (int i = 0; i < modules.length; i++) {
			SwerveModuleState currentState = modules[i].getCurrentState();
			lastCycleLimitedTargetVelocitiesMetersPerSecond[i] = new Translation2d(currentState.speedMetersPerSecond, currentState.angle);
		}
	}

	private double getMaxAccelerationMetersPerSecondSquared(ModuleUtil.ModulePosition modulePosition, DriveAcceleration driveAcceleration) {
		if (driveAcceleration == DriveAcceleration.DEFAULT) {
			return RealSwerveConstants.ACCELERATION_AT_12_VOLTS_METERS_PER_SECOND_SQUARED;
		}

		return switch (modulePosition) {
			case FRONT_LEFT -> RealSwerveConstants.FRONT_LEFT_MODULE_SKID_PREVENTION_ACCELERATION_LIMIT_METERS_PER_SECOND_SQUARED;
			case FRONT_RIGHT -> RealSwerveConstants.FRONT_RIGHT_MODULE_SKID_PREVENTION_ACCELERATION_LIMIT_METERS_PER_SECOND_SQUARED;
			case BACK_LEFT -> RealSwerveConstants.BACK_LEFT_MODULE_SKID_PREVENTION_ACCELERATION_LIMIT_METERS_PER_SECOND_SQUARED;
			case BACK_RIGHT -> RealSwerveConstants .BACK_RIGHT_MODULE_SKID_PREVENTION_ACCELERATION_LIMIT_METERS_PER_SECOND_SQUARED;
		};
	}

	private double getAccelerationScalingFactor(SwerveModuleState[] targetModuleStates, DriveAcceleration driveAcceleration, double cycleTimeSeconds) {
		double scalingFactor = 1.0;

		for (int i = 0; i < modules.length; i++) {
			Translation2d previousVelocity = lastCycleLimitedTargetVelocitiesMetersPerSecond[i];
			Translation2d targetVelocity = new Translation2d(targetModuleStates[i].speedMetersPerSecond, targetModuleStates[i].angle);

			double maximumVelocityChange = getMaxAccelerationMetersPerSecondSquared(ModuleUtil.ModulePosition.values()[i], driveAcceleration) * cycleTimeSeconds;

			double requestedVelocityChange = targetVelocity.minus(previousVelocity).getNorm();

			if (requestedVelocityChange > WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM) {
				scalingFactor = Math.min(scalingFactor, maximumVelocityChange / requestedVelocityChange);
			}
		}

		return Math.min(scalingFactor, 1.0);
	}

	public void setTargetStates(SwerveModuleState[] moduleStates, boolean isClosedLoop, DriveAcceleration driveAcceleration) {
		if (driveAcceleration != previousDriveAcceleration) {
			resetTargetVelocitiesMetersPerSecond();
			previousDriveAcceleration = driveAcceleration;
		}

		double cycleTimeSeconds = TimeUtil.getLatestCycleTimeSeconds();
		double scalingFactor = getAccelerationScalingFactor(moduleStates, driveAcceleration, cycleTimeSeconds);
		double[] targetLimitedAccelerationsMetersPerSecondSquared = new double[modules.length];

		for (int i = 0; i < modules.length; i++) {
			Translation2d previousVelocity = lastCycleLimitedTargetVelocitiesMetersPerSecond[i];
			Translation2d targetVelocity = new Translation2d(moduleStates[i].speedMetersPerSecond, moduleStates[i].angle);

			Translation2d limitedVelocity = previousVelocity.plus(
					targetVelocity.minus(previousVelocity).times(scalingFactor)
			);

			double limitedSpeedMetersPerSecond = limitedVelocity.getNorm();

			if (limitedSpeedMetersPerSecond > WPILibPoseEstimatorConstants.MAXIMUM_NEGLIGIBLE_VECTOR_NORM) {
				moduleStates[i].angle = limitedVelocity.getAngle();
			}

			moduleStates[i].speedMetersPerSecond = limitedSpeedMetersPerSecond;
			targetLimitedAccelerationsMetersPerSecondSquared[i] = limitedVelocity.minus(previousVelocity).getNorm() / cycleTimeSeconds;
			lastCycleLimitedTargetVelocitiesMetersPerSecond[i] = limitedVelocity;

			modules[i].setTargetState(moduleStates[i], isClosedLoop);
		}

		Logger.recordOutput(logPath + "/TargetAccelerationMetersPerSecondsSquared", targetLimitedAccelerationsMetersPerSecondSquared);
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
