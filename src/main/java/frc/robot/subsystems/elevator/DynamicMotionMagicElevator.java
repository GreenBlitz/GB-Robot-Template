package frc.robot.subsystems.elevator;

import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.IRequest;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;

public class DynamicMotionMagicElevator extends Elevator {

	public DynamicMotionMagicElevatorCommandsBuilder commandsBuilder;
	private final IDynamicMotionMagicRequest dynamicMotionMagicRequest;

	public DynamicMotionMagicElevator(
		String logPath,
		ControllableMotor motor,
		ElevatorMotorSignals signals,
		IRequest<Double> voltageRequest,
		IDynamicMotionMagicRequest dynamicMotionMagicRequest,
		double kg
	) {
		super(logPath, motor, signals, dynamicMotionMagicRequest, voltageRequest, kg);
		this.dynamicMotionMagicRequest = dynamicMotionMagicRequest;
	}

	public void changeLimitation(double maxAcceleration, double maxVelocity) {
		dynamicMotionMagicRequest.withMaxVelocityAPS(Angle2d.fromRotations(maxVelocity));
		dynamicMotionMagicRequest.withMaxAccelerationAPSSquared(Angle2d.fromRadians(maxAcceleration));
		motor.applyRequest(dynamicMotionMagicRequest);
	}

	public DynamicMotionMagicElevatorCommandsBuilder getDynamicMotionMagicCommandsBuilder() {
		return commandsBuilder;
	}

	public void newPositionAngle(Angle2d target, double maxAcceleration, double maxVelocity) {
		dynamicMotionMagicRequest.withMaxVelocityAPS(Angle2d.fromRotations(maxVelocity));
		dynamicMotionMagicRequest.withMaxAccelerationAPSSquared(Angle2d.fromRadians(maxAcceleration));
		dynamicMotionMagicRequest.withSetPoint(target);
		motor.applyRequest(dynamicMotionMagicRequest);
	}

	public void newPositionMeters(double targetMeters, double wheelDiameters, double maxAcceleration, double maxVelocity) {
		dynamicMotionMagicRequest.withMaxVelocityAPS(Angle2d.fromRotations(maxVelocity));
		dynamicMotionMagicRequest.withMaxAccelerationAPSSquared(Angle2d.fromRadians(maxAcceleration));
		dynamicMotionMagicRequest.withSetPoint(Conversions.distanceToAngle(targetMeters, wheelDiameters));
		motor.applyRequest(dynamicMotionMagicRequest);
	}

}
