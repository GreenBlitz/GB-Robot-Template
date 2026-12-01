package frc.robot.subsystems.roller;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.subsystems.GBSubsystem;
import org.littletonrobotics.junction.Logger;

public class Roller extends GBSubsystem {

	protected final ControllableMotor motor;
	private final RollerSignals signals;
	private final IRequest<Double> voltageRequest;
	private final RollerCommandsBuilder commandsBuilder;
	private Rotation2d targetPosition;

	public Roller(String logPath, ControllableMotor motor, RollerSignals signals, IRequest<Double> voltageRequest) {
		super(logPath);
		this.motor = motor;
		this.signals = signals;
		this.voltageRequest = voltageRequest;
		this.commandsBuilder = new RollerCommandsBuilder(this);

		this.targetPosition = Rotation2d.kZero;
		motor.resetPosition(targetPosition);
		setDefaultCommand(commandsBuilder.stop());
	}

	public RollerCommandsBuilder getCommandsBuilder() {
		return commandsBuilder;
	}

	public void updateTargetPosition(Rotation2d targetPosition) {
		this.targetPosition = targetPosition;
	}

	public void setVoltage(double voltage) {
		motor.applyRequest(voltageRequest.withSetPoint(voltage));
	}

	public void setPower(double power) {
		motor.setPower(power);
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

	public Rotation2d getPosition() {
		return signals.position().getLatestValue();
	}

	public Rotation2d getVelocity() {
		return signals.velocity().getLatestValue();
	}

	public boolean isAtPosition(Rotation2d position, Rotation2d tolerance) {
		return signals.position().isNear(position, tolerance);
	}

	public boolean isBehindPosition(Rotation2d position) {
		return signals.position().isLess(position);
	}

	public boolean isPastPosition(Rotation2d position) {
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
		motor.updateInputs(signals.voltage(), signals.statorCurrent(), signals.velocity(), signals.position());
		Logger.recordOutput(getLogPath() + "/PositionTarget", targetPosition);
	}

}
