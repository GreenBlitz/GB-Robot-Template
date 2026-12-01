package frc.robot.subsystems.roller;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.hardware.interfaces.ControllableMotor;
import org.littletonrobotics.junction.Logger;

public class VelocityRoller extends Roller {

	private final IRequest<Rotation2d> velocityRequest;
	private final VelocityRollerCommandsBuilder commandsBuilder;

	public VelocityRoller(
		String logPath,
		ControllableMotor motor,
		RollerSignals signals,
		IRequest<Double> voltageRequest,
		IRequest<Rotation2d> velocityRequest
	) {
		super(logPath, motor, signals, voltageRequest);
		this.velocityRequest = velocityRequest;
		this.commandsBuilder = new VelocityRollerCommandsBuilder(this);
		setDefaultCommand(commandsBuilder.stop());
	}

	@Override
	public VelocityRollerCommandsBuilder getCommandsBuilder() {
		return commandsBuilder;
	}

	public void setVelocity(Rotation2d targetVelocity) {
		motor.applyRequest(velocityRequest.withSetPoint(targetVelocity));
	}

	@Override
	public void stop() {
		super.stop();
		velocityRequest.withSetPoint(Rotation2d.kZero);
	}

	@Override
	public void update() {
		super.update();
		Logger.recordOutput(getLogPath() + "/TargetVelocity", velocityRequest.getSetPoint());
	}

}
