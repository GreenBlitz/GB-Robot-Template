package frc.robot.subsystems.arm;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.hardware.interfaces.VelocityPositionRequest;
import org.littletonrobotics.junction.Logger;

public class VelocityPositionArm extends Arm {

	private final VelocityPositionRequest velocityPositionRequest;

	public VelocityPositionArm(
		String logPath,
		ControllableMotor motor,
		ArmSignals signals,
		IRequest<Double> voltageRequest,
		IRequest<Double> currentRequest,
		VelocityPositionRequest velocityPositionRequest,
		double kG
	) {
		super(logPath, motor, signals, voltageRequest, currentRequest, velocityPositionRequest, kG);
		this.velocityPositionRequest = velocityPositionRequest;
	}

	public void setTargetPositionVelocity(Rotation2d targetPosition, Rotation2d targetVelocity) {
		velocityPositionRequest.withSetPoint(targetPosition);
		velocityPositionRequest.setVelocity(targetVelocity);
		motor.applyRequest(velocityPositionRequest);
	}

	@Override
	public void setTargetPosition(Rotation2d targetPosition) {
		setTargetPositionVelocity(targetPosition, Rotation2d.kZero);
	}

	@Override
	public void log() {
		super.log();
		Logger.recordOutput(getLogPath() + "/TargetVelocity", velocityPositionRequest.getVelocityRPS());
	}

}
