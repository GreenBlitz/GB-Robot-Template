package frc.robot.subsystems.elevator;

import edu.wpi.first.math.MathUtil;
import frc.robot.hardware.interfaces.*;
import frc.robot.subsystems.GBSubsystem;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;

public class Elevator extends GBSubsystem {

	public final ControllableMotor motor;
	private ElevatorConstants elevatorConstants = new ElevatorConstants();
	private final ElevatorMotorSignals signals;
	private final IFeedForwardRequest positionRequest;
	private final IRequest<Double> voltageRequest;
	private final ElevatorCommandsBuilder commandsBuilder;

	public Elevator(
			String logPath,
			ControllableMotor motor,
			ElevatorMotorSignals signals,
			IFeedForwardRequest positionRequest,
			IRequest<Double> voltageRequest,
			double kg
	) {
		super(logPath);
		this.motor = motor;
		this.signals = signals;
		this.positionRequest = positionRequest;
		this.voltageRequest = voltageRequest;
		this.commandsBuilder = new ElevatorCommandsBuilder(this);
		setDefaultCommand(getCommandsBuilder().stayInPlace());
	}

	public ElevatorCommandsBuilder getCommandsBuilder() {
		return commandsBuilder;
	}

	public double getElevatorPositionMeters() {
		return convertRotationsToMeters(signals.position().getLatestValue());
	}

	public void updateInputs() {
		motor.updateInputs(signals.position(), signals.current(), signals.velocity(), signals.voltageSignal());
	}

	public void setPosition(double positionMeters) {
		Angle2d convertedPosition = convertMetersToRotations(positionMeters);
		motor.resetPosition(convertedPosition);
	}

	public void setBrake(boolean brake) {
		motor.setBrake(brake);
	}

	public void stop() {
		motor.stop();
	}

	public void setPower(double power) {
		motor.setPower(power);
	}

	public void setVoltage(double voltage) {
		motor.applyRequest(voltageRequest.withSetPoint(voltage));
	}

	public void setTargetPosition(Angle2d targetPosition) {
		motor.applyRequest(
				positionRequest.withSetPoint(targetPosition)
		);
	}

	public void setTargetPositionMeters(
			double targetPositionMeters
	) {
		setTargetPosition(convertMetersToRotations(targetPositionMeters));
	}

	protected void stayInPlace() {
		setTargetPositionMeters(getElevatorPositionMeters());
	}

	public boolean isAtPosition(double positionMeters, double toleranceMeters) {
		return MathUtil.isNear(positionMeters, getElevatorPositionMeters(), toleranceMeters);
	}

	public boolean isPastPosition(double positionMeters) {
		return signals.position().getAndUpdateValue().getRotations() > convertMetersToRotations(positionMeters).getRotations();
	}

	public boolean isBeforePosition(double positionMeters) {
		return signals.position().getAndUpdateValue().getRotations() < convertMetersToRotations(positionMeters).getRotations();
	}

	public double convertRotationsToMeters(Angle2d position) {
		return Conversions.angleToDistance(position, elevatorConstants.drumHeightMeters());
	}

	public Angle2d convertMetersToRotations(double meters) {
		return Conversions.distanceToAngle(meters, elevatorConstants.drumHeightMeters());
	}
}
