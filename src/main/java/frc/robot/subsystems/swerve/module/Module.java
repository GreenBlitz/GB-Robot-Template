package frc.robot.subsystems.swerve.module;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.constants.MathConstants;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IAngleEncoder;
import frc.robot.subsystems.swerve.module.extrainputs.DriveInputsAutoLogged;
import frc.robot.subsystems.swerve.module.extrainputs.ModuleInputsAutoLogged;
import frc.robot.subsystems.swerve.module.records.DriveRequests;
import frc.robot.subsystems.swerve.module.records.DriveSignals;
import frc.robot.subsystems.swerve.module.records.EncoderSignals;
import frc.robot.subsystems.swerve.module.records.ModuleSpecificConstants;
import frc.robot.subsystems.swerve.module.records.SteerRequests;
import frc.robot.subsystems.swerve.module.records.SteerSignals;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.ToleranceMath;
import frc.utils.calibration.sysid.SysIdCalibrator;
import org.littletonrobotics.junction.Logger;

import java.util.Arrays;
import java.util.Optional;

public class Module {

	private final ModuleSpecificConstants constants;

	private final Optional<IAngleEncoder> encoder;
	private final Optional<EncoderSignals> encoderSignals;

	private final ControllableMotor steer;
	private final SteerRequests steerRequests;
	private final SteerSignals steerSignals;

	private final ControllableMotor drive;
	private final DriveRequests driveRequests;
	private final DriveSignals driveSignals;

	private final ModuleInputsAutoLogged moduleInputs;
	private final DriveInputsAutoLogged driveInputs;

	private SwerveModuleState targetState;
	private Angle2d startingSteerPosition;
	private boolean isClosedLoop;

	public Module(
		ModuleSpecificConstants constants,
		IAngleEncoder encoder,
		EncoderSignals encoderSignals,
		ControllableMotor steer,
		SteerRequests steerRequests,
		SteerSignals steerSignals,
		ControllableMotor drive,
		DriveRequests driveRequests,
		DriveSignals driveSignals
	) {
		this.constants = constants;

		this.encoder = Optional.of(encoder);
		this.encoderSignals = Optional.of(encoderSignals);

		this.steer = steer;
		this.steerRequests = steerRequests;
		this.steerSignals = steerSignals;

		this.drive = drive;
		this.driveRequests = driveRequests;
		this.driveSignals = driveSignals;

		this.targetState = new SwerveModuleState();
		this.startingSteerPosition = new Angle2d();
		this.isClosedLoop = ModuleConstants.DEFAULT_IS_CLOSE_LOOP;
		this.moduleInputs = new ModuleInputsAutoLogged();
		this.driveInputs = new DriveInputsAutoLogged();

		updateInputs();
		resetSteerByEncoder();
	}

	public Module(
		ModuleSpecificConstants constants,
		ControllableMotor steer,
		SteerRequests steerRequests,
		SteerSignals steerSignals,
		ControllableMotor drive,
		DriveRequests driveRequests,
		DriveSignals driveSignals
	) {
		this.constants = constants;

		this.encoder = Optional.empty();
		this.encoderSignals = Optional.empty();

		this.steer = steer;
		this.steerRequests = steerRequests;
		this.steerSignals = steerSignals;

		this.drive = drive;
		this.driveRequests = driveRequests;
		this.driveSignals = driveSignals;

		this.targetState = new SwerveModuleState();
		this.startingSteerPosition = new Angle2d();
		this.isClosedLoop = ModuleConstants.DEFAULT_IS_CLOSE_LOOP;
		this.moduleInputs = new ModuleInputsAutoLogged();
		this.driveInputs = new DriveInputsAutoLogged();

		updateInputs();
	}

	public ModuleSpecificConstants getConstants() {
		return constants;
	}

	public SysIdCalibrator.SysIdConfigInfo getSteerSysIdConfigInfo() {
		return steer.getSysidConfigInfo();
	}

	public SysIdCalibrator.SysIdConfigInfo getDriveSysIdConfigInfo() {
		return drive.getSysidConfigInfo();
	}

	public Translation2d getPositionFromCenterMeters() {
		return constants.positionFromCenterMeters();
	}

	public double toDriveMeters(Angle2d angle) {
		return Conversions.angleToDistance(angle, constants.wheelDiameterMeters());
	}


	private void fixDriveInputsCoupling() {
		driveInputs.uncoupledVelocityAPS = ModuleUtil
			.uncoupleDriveAngle(driveSignals.velocity().getLatestValue(), steerSignals.velocity().getLatestValue(), constants.couplingRatio());

		driveInputs.uncoupledPositions = new Angle2d[driveSignals.position().asArray().length];
		for (int i = 0; i < driveInputs.uncoupledPositions.length; i++) {
			Angle2d steerDelta = Angle2d
				.fromRotations(steerSignals.position().asArray()[i].getRotations() - startingSteerPosition.getRotations());
			driveInputs.uncoupledPositions[i] = ModuleUtil
				.uncoupleDriveAngle(driveSignals.position().asArray()[i], steerDelta, constants.couplingRatio());
		}
	}

	public void updateInputs() {
		steer.updateSimulation();
		drive.updateSimulation();

		if (encoder.isPresent() && encoderSignals.isPresent()) {
			encoder.get().updateInputs(encoderSignals.get().position());
		}
		steer.updateInputs(steerSignals.position(), steerSignals.velocity(), steerSignals.current(), steerSignals.voltage());
		drive.updateInputs(driveSignals.position(), driveSignals.velocity(), driveSignals.current(), driveSignals.voltage());

		fixDriveInputsCoupling();

		driveInputs.velocityMetersPerSecond = toDriveMeters(driveInputs.uncoupledVelocityAPS);
		driveInputs.positionsMeters = Arrays.stream(driveInputs.uncoupledPositions).mapToDouble(this::toDriveMeters).toArray();

		moduleInputs.isClosedLoop = isClosedLoop;
		moduleInputs.targetState = targetState;

		Logger.processInputs(constants.logPath() + "/ModuleControl", moduleInputs);
		Logger.processInputs(constants.logPath() + "/DriveConversions", driveInputs);
	}


	public void setClosedLoop(boolean closedLoop) {
		isClosedLoop = closedLoop;
	}

	public void setBrake(boolean brake) {
		steer.setBrake(brake);
		drive.setBrake(brake);
	}

	public void resetSteerByEncoder() {
		if (encoder.isPresent() && encoderSignals.isPresent()) {
			startingSteerPosition = encoderSignals.get().position().getLatestValue();
			steer.resetPosition(startingSteerPosition);
		}
	}


	public void stop() {
		targetState = new SwerveModuleState(0, getSteerPosition().toRotation2d());
		moduleInputs.controlMode = ModuleUtil.ControlMode.TARGET_STATE.toLog();
		steer.stop();
		drive.stop();
	}

	public void setDriveCurrent(double current) {
		drive.applyRequest(driveRequests.torqueCurrent().withSetPoint(current));
	}

	public void setDriveVoltage(double voltage) {
		setDriveVoltage(voltage, false);
	}

	private void setDriveVoltage(double voltage, boolean usingTargetState) {
		setClosedLoop(false);
		if (!usingTargetState) {
			moduleInputs.controlMode = ModuleUtil.ControlMode.CUSTOM.toLog();
		}
		drive.applyRequest(driveRequests.voltage().withSetPoint(voltage));
	}

	public void setSteerVoltage(double voltage) {
		moduleInputs.controlMode = ModuleUtil.ControlMode.CUSTOM.toLog();
		steer.applyRequest(steerRequests.voltage().withSetPoint(voltage));
	}


	public void pointToCenter() {
		double angleRadians = Math.atan(constants.positionFromCenterMeters().getY() / constants.positionFromCenterMeters().getX());
		pointSteer(Angle2d.fromRadians(angleRadians), true);
	}

	public void pointInCircle() {
		double angleRadians = Math.atan(constants.positionFromCenterMeters().getY() / constants.positionFromCenterMeters().getX());
		angleRadians -= MathConstants.COUNTER_CLOCKWISE_90DEG.getRadians();
		pointSteer(Angle2d.fromRadians(angleRadians), true);
	}

	public void pointSteer(Angle2d steerTargetPosition, boolean optimize) {
		SwerveModuleState moduleState = new SwerveModuleState(0, steerTargetPosition.toRotation2d());
		if (optimize) {
			moduleState.optimize(getSteerPosition().toRotation2d());
		}
		targetState.angle = moduleState.angle;
		moduleInputs.controlMode = ModuleUtil.ControlMode.TARGET_STATE.toLog();
		setTargetSteerPosition(Angle2d.fromRotation2d(targetState.angle));
	}


	public void setTargetState(SwerveModuleState targetState, boolean isClosedLoop) {
		targetState.optimize(getSteerPosition().toRotation2d());
		targetState.cosineScale(getSteerPosition().toRotation2d());

		this.targetState = targetState;
		moduleInputs.controlMode = ModuleUtil.ControlMode.TARGET_STATE.toLog();

		setTargetSteerPosition(Angle2d.fromRotation2d(this.targetState.angle));
		setTargetVelocity(this.targetState.speedMetersPerSecond, isClosedLoop);
	}

	private void setTargetSteerPosition(Angle2d targetSteerPosition) {
		steer.applyRequest(steerRequests.position().withSetPoint(targetSteerPosition));
	}

	public void setTargetVelocity(double targetVelocityMetersPerSecond, boolean isClosedLoop) {
		if (isClosedLoop) {
			setTargetClosedLoopVelocity(targetVelocityMetersPerSecond);
		} else {
			setTargetOpenLoopVelocity(targetVelocityMetersPerSecond);
		}
	}

	public void setTargetClosedLoopVelocity(double targetVelocityMetersPerSecond) {
		setClosedLoop(true);
		Angle2d targetVelocityPerSecond = Conversions.distanceToAngle(targetVelocityMetersPerSecond, constants.wheelDiameterMeters());
		Angle2d coupledVelocityPerSecond = ModuleUtil
			.coupleDriveAngle(targetVelocityPerSecond, steerSignals.velocity().getLatestValue(), constants.couplingRatio());
		drive.applyRequest(driveRequests.velocity().withSetPoint(coupledVelocityPerSecond));
	}

	public void setTargetOpenLoopVelocity(double targetVelocityMetersPerSecond) {
		double voltage = ModuleUtil.velocityToOpenLoopVoltage(
			targetVelocityMetersPerSecond,
			steerSignals.velocity().getLatestValue(),
			constants.couplingRatio(),
			constants.velocityAt12VoltsPerSecond(),
			constants.wheelDiameterMeters(),
			ModuleConstants.VOLTAGE_COMPENSATION_SATURATION
		);
		setDriveVoltage(voltage, true);
	}


	/**
	 * The odometry thread can update itself faster than the main code loop (which is 50 hertz). Instead of using the latest odometry update, the
	 * accumulated odometry positions since the last loop to get a more accurate position.
	 *
	 * @param odometryUpdateIndex the index of the odometry update
	 * @return the position of the module at the given odometry update index
	 */
	public SwerveModulePosition getOdometryPosition(int odometryUpdateIndex) {
		return new SwerveModulePosition(
			driveInputs.positionsMeters[odometryUpdateIndex],
			steerSignals.position().asArray()[odometryUpdateIndex].toRotation2d()
		);
	}

	public int getNumberOfOdometrySamples() {
		return Math.min(driveInputs.positionsMeters.length, steerSignals.position().asArray().length);
	}

	public SwerveModuleState getTargetState() {
		return targetState;
	}

	public SwerveModuleState getCurrentState() {
		return new SwerveModuleState(getDriveVelocityMetersPerSecond(), getSteerPosition().toRotation2d());
	}

	public Angle2d getDrivePosition() {
		return driveInputs.uncoupledPositions[driveInputs.uncoupledPositions.length - 1];
	}

	public double getDriveVelocityMetersPerSecond() {
		return driveInputs.velocityMetersPerSecond;
	}

	public Angle2d getSteerPosition() {
		return steerSignals.position().getLatestValue();
	}


	public boolean isAtTargetVelocity(double speedToleranceMetersPerSecond) {
		return ToleranceMath.isNear(getTargetState().speedMetersPerSecond, getDriveVelocityMetersPerSecond(), speedToleranceMetersPerSecond);
	}

	public boolean isSteerAtTargetPosition(Angle2d steerPositionTolerance, Angle2d steerVelocityPerSecondDeadband) {
		boolean isStopped = Math.abs(steerSignals.velocity().getLatestValue().getRadians()) <= steerVelocityPerSecondDeadband.getRadians();
		if (!isStopped) {
			return false;
		}
		boolean isAtSteerPosition = ToleranceMath
			.isNearWrapped(Angle2d.fromRotation2d(getTargetState().angle), getSteerPosition(), steerPositionTolerance);
		return isAtSteerPosition;
	}

	public boolean isAtTargetState(
		Angle2d steerPositionTolerance,
		Angle2d steerVelocityPerSecondDeadband,
		double speedToleranceMetersPerSecond
	) {
		return isSteerAtTargetPosition(steerPositionTolerance, steerVelocityPerSecondDeadband)
			&& isAtTargetVelocity(speedToleranceMetersPerSecond);
	}

}
