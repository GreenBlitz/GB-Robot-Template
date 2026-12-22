package frc.robot.subsystems.swerve.module;

import frc.robot.hardware.interfaces.BufferedInputSignal;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.constants.MathConstants;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IAngleEncoder;
import frc.robot.hardware.interfaces.InputSignal;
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

public class Module {

	private final ModuleSpecificConstants constants;

	private final IAngleEncoder encoder;
	private final EncoderSignals encoderSignals;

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

		this.encoder = encoder;
		this.encoderSignals = encoderSignals;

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
		this.driveInputs = driveSignals.position() instanceof BufferedInputSignal<?> ? new BufferedDriveInputs() : new DriveInputsAutoLogged();

		updateInputs();
		resetSteerByEncoder();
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

		if (driveInputs instanceof BufferedDriveInputs buffered) {
			buffered.latestPosition = uncouplePosition(driveSignals.position().getLatestValue(), steerSignals.position().getLatestValue());
		}
		Angle2d[] drivePositions = driveSignals.position().asArray();
		Angle2d[] steerPositions = steerSignals.position().asArray();
		int sampleCount = Math.min(drivePositions.length, steerPositions.length);
		driveInputs.uncoupledPositions = new Angle2d[sampleCount];
		for (int i = 0; i < sampleCount; i++) {
			driveInputs.uncoupledPositions[i] = uncouplePosition(drivePositions[i], steerPositions[i]);
		}
	}

	private Angle2d uncouplePosition(Angle2d drivePosition, Angle2d steerPosition) {
		Angle2d steerDelta = Angle2d.fromRotations(steerPosition.getRotations() - startingSteerPosition.getRotations());
		return ModuleUtil.uncoupleDriveAngle(drivePosition, steerDelta, constants.couplingRatio());
	}

	public void updateInputs() {
		steer.updateSimulation();
		drive.updateSimulation();

		encoder.updateInputs(encoderSignals.position());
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
		startingSteerPosition = encoderSignals.position().getLatestValue();
		steer.resetPosition(startingSteerPosition);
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

	public SwerveModuleState getOdometryState(int index) {
		Angle2d driveVelocity = ModuleUtil
			.uncoupleDriveAngle(driveSignals.velocity().asArray()[index], steerSignals.velocity().asArray()[index], constants.couplingRatio());
		return new SwerveModuleState(toDriveMeters(driveVelocity), steerSignals.position().asArray()[index].toRotation2d());
	}

	boolean usesBufferedOdometry() {
		return BufferedInputSignal.isBuffered(driveSignals.position())
			|| BufferedInputSignal.isBuffered(steerSignals.position())
			|| BufferedInputSignal.isBuffered(driveSignals.velocity())
			|| BufferedInputSignal.isBuffered(steerSignals.velocity());
	}

	private static boolean hasAngleSample(InputSignal<Angle2d> signal, int index) {
		return BufferedInputSignal.isBuffered(signal)
			&& BufferedInputSignal.hasFrame(signal, index)
			&& Double.isFinite(signal.asArray()[index].getRadians());
	}

	boolean hasOdometryFrame(int index, double timestampSeconds) {
		// Compensated positions share the frame clock. Rates retain their individual acquisition times.
		return hasAngleSample(driveSignals.position(), index)
			&& hasAngleSample(steerSignals.position(), index)
			&& hasAngleSample(driveSignals.velocity(), index)
			&& hasAngleSample(steerSignals.velocity(), index)
			&& driveSignals.position().getTimestamps()[index] == timestampSeconds
			&& steerSignals.position().getTimestamps()[index] == timestampSeconds
			&& Double.isFinite(driveInputs.positionsMeters[index]);
	}

	int getMaxOdometryFrameCount() {
		int drive = Math.max(BufferedInputSignal.slotCount(driveSignals.position()), BufferedInputSignal.slotCount(driveSignals.velocity()));
		int steer = Math.max(BufferedInputSignal.slotCount(steerSignals.position()), BufferedInputSignal.slotCount(steerSignals.velocity()));
		return Math.max(drive, steer);
	}

	public int getNumberOfOdometrySamples() {
		if (!usesBufferedOdometry()) {
			return Math.min(driveInputs.positionsMeters.length, steerSignals.position().asArray().length);
		}
		int driveCount = Math
			.min(BufferedInputSignal.frameCount(driveSignals.position()), BufferedInputSignal.frameCount(driveSignals.velocity()));
		int steerCount = Math
			.min(BufferedInputSignal.frameCount(steerSignals.position()), BufferedInputSignal.frameCount(steerSignals.velocity()));
		return Math.min(driveInputs.positionsMeters.length, Math.min(driveCount, steerCount));
	}

	public double[] getOdometryTimestampsSeconds() {
		return driveSignals.position().getTimestamps();
	}

	public SwerveModuleState getTargetState() {
		return targetState;
	}

	public SwerveModuleState getCurrentState() {
		return new SwerveModuleState(getDriveVelocityMetersPerSecond(), getSteerPosition().toRotation2d());
	}

	public Angle2d getDrivePosition() {
		if (driveInputs instanceof BufferedDriveInputs buffered && usesBufferedOdometry()) {
			return buffered.latestPosition;
		}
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
