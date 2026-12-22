package frc.robot.subsystems.roller;

import frc.constants.MathConstants;
import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.subsystems.GBSubsystem;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.Logger;

public class Roller extends GBSubsystem {

	protected final ControllableMotor motor;
	private final RollerSignals signals;
	private final IRequest<Double> voltageRequest;
	private final RollerCommandsBuilder commandsBuilder;
	private Angle2d targetPosition;

	private Angle2d acceleration = new Angle2d(0);
	private Angle2d previousVelocity = new Angle2d(0);

	public Roller(String logPath, ControllableMotor motor, RollerSignals signals, IRequest<Double> voltageRequest) {
		super(logPath);
		this.motor = motor;
		this.signals = signals;
		this.voltageRequest = voltageRequest;
		this.commandsBuilder = new RollerCommandsBuilder(this);

		this.targetPosition = MathConstants.ZERO_DEGREES;
		this.motor.resetPosition(targetPosition);
		setDefaultCommand(commandsBuilder.stop());
	}

	public RollerCommandsBuilder getCommandsBuilder() {
		return commandsBuilder;
	}

	public void updateTargetPosition(Angle2d targetPosition) {
		this.targetPosition = targetPosition;
	}

	public void setVoltage(double voltage) {
		motor.applyRequest(voltageRequest.withSetPoint(voltage));
	}

	public void setPower(double power) {
		motor.setPower(power);
	}

	public Angle2d getAcceleration() {
		return acceleration;
	}

	public void stop() {
		motor.stop();
	}

	public void setBrake(boolean brake) {
		motor.setBrake(brake);
	}

	public double getVoltage() {
		return signals.voltage().getLatestValue();
	}

	public double getCurrent() {
		return signals.statorCurrent().getLatestValue();
	}

	public Angle2d getPosition() {
		return signals.position().getLatestValue();
	}

	public Angle2d getVelocity() {
		return signals.velocity().getLatestValue();
	}

	public boolean isAtVelocity(Angle2d velocity, Angle2d tolerance) {
		return signals.velocity().isNear(velocity, tolerance);
	}

	public boolean isAtPosition(Angle2d position, Angle2d tolerance) {
		return signals.position().isNear(position, tolerance);
	}

	public boolean isBehindPosition(Angle2d position) {
		return signals.position().isLess(position);
	}

	public boolean isPastPosition(Angle2d position) {
		return signals.position().isGreater(position);
	}

	public boolean isPastTargetPosition() {
		return isPastPosition(targetPosition);
	}

	public boolean isBehindTargetPosition() {
		return isBehindPosition(targetPosition);
	}

	public void update() {
		motor.updateSimulation();
		motor.updateInputs(signals.voltage(), signals.statorCurrent(), signals.position(), signals.velocity());
		Logger.recordOutput(getLogPath() + "/PositionTarget", targetPosition);

		double dt = TimeUtil.getLatestCycleTimeSeconds();

		double previousVelocityRotations = previousVelocity.getRotations();
		Angle2d dv = Angle2d.fromRotations(signals.velocity().getLatestValue().getRotations() - previousVelocityRotations);

		if (dt > 0) {
			acceleration = Angle2d.fromRotations(dv.getRotations() / dt);
		}

		Logger.recordOutput(getLogPath() + "/dv", dv);
		Logger.recordOutput(getLogPath() + "/acceleration", acceleration.getRotations());

		previousVelocity = signals.velocity().getLatestValue();
	}

}
