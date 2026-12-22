package frc.robot.subsystems.swerve.module;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;

public class Modules {

	private final Module[] modules;
	private final String logPath;

	public Modules(String logPath, Module... modules) {
		this.logPath = logPath + ModuleConstants.MODULES_LOG_PATH_ADDITION;
		this.modules = modules;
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


	public void pointWheels(Angle2d targetSteerPosition, boolean optimize) {
		for (Module module : modules) {
			module.pointSteer(targetSteerPosition, optimize);
		}
	}

	public void pointWheelsInCircle() {
		Arrays.stream(modules).forEach(Module::pointInCircle);
	}

	public void pointWheelsInX() {
		stop();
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

	public void setTargetStates(SwerveModuleState[] moduleStates, boolean isClosedLoop) {
		for (int i = 0; i < modules.length; i++) {
			modules[i].setTargetState(moduleStates[i], isClosedLoop);
		}
	}


	public Translation2d[] getModulePositionsFromCenterMeters() {
		return Arrays.stream(modules).map(Module::getPositionFromCenterMeters).toArray(Translation2d[]::new);
	}

	public boolean usesBufferedOdometry() {
		for (Module module : modules) {
			if (module.usesBufferedOdometry()) {
				return true;
			}
		}
		return false;
	}

	public boolean hasOdometryFrame(int index, double timestampSeconds) {
		for (Module module : modules) {
			if (!module.hasOdometryFrame(index, timestampSeconds)) {
				return false;
			}
		}
		return true;
	}

	public int getMaxOdometryFrameCount() {
		int count = 0;
		for (Module module : modules) {
			count = Math.max(count, module.getMaxOdometryFrameCount());
		}
		return count;
	}

	public int getNumberOfOdometrySamples() {
		int numberOfOdometrySamples = modules[0].getNumberOfOdometrySamples();
		for (int i = 1; i < modules.length; i++) {
			numberOfOdometrySamples = Math.min(numberOfOdometrySamples, modules[i].getNumberOfOdometrySamples());
		}
		return numberOfOdometrySamples;
	}

	public double[] getOdometryTimestampsSeconds() {
		return modules[0].getOdometryTimestampsSeconds();
	}

	public SwerveModuleState[] getTargetStates() {
		return Arrays.stream(modules).map(Module::getTargetState).toArray(SwerveModuleState[]::new);
	}

	public SwerveModuleState[] getOdometryStates(int index) {
		SwerveModuleState[] states = new SwerveModuleState[modules.length];
		for (int i = 0; i < modules.length; i++) {
			states[i] = modules[i].getOdometryState(index);
		}
		return states;
	}

	public SwerveModuleState[] getCurrentStates() {
		return Arrays.stream(modules).map(Module::getCurrentState).toArray(SwerveModuleState[]::new);
	}

	public Angle2d[] getDrivesPositions() {
		return Arrays.stream(modules).map(Module::getDrivePosition).toArray(Angle2d[]::new);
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

	public boolean isSteerAtTargetPositions(Angle2d steerPositionTolerance, Angle2d steerVelocityPerSecondDeadband) {
		for (Module module : modules) {
			if (!module.isSteerAtTargetPosition(steerPositionTolerance, steerVelocityPerSecondDeadband)) {
				return false;
			}
		}
		return true;
	}

	public boolean isAtTargetStates(
		Angle2d steerPositionTolerance,
		Angle2d steerVelocityPerSecondDeadband,
		double speedToleranceMetersPerSecond
	) {
		return isSteerAtTargetPositions(steerPositionTolerance, steerVelocityPerSecondDeadband)
			&& isAtTargetVelocities(speedToleranceMetersPerSecond);
	}

}
