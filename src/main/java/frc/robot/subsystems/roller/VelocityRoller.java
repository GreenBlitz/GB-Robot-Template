package frc.robot.subsystems.roller;

import frc.constants.MathConstants;
import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.hardware.interfaces.ControllableMotor;

public class VelocityRoller extends Roller {

	private Angle2d acceleration = new Angle2d();
	private Angle2d previousVelocity = new Angle2d();
	private final IRequest<Angle2d> velocityRequest;
	private final VelocityRollerCommandsBuilder commandsBuilder;

	public VelocityRoller(
		String logPath,
		ControllableMotor motor,
		RollerSignals signals,
		IRequest<Double> voltageRequest,
		IRequest<Angle2d> velocityRequest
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

	public void setVelocity(Angle2d targetVelocity) {
		motor.applyRequest(velocityRequest.withSetPoint(targetVelocity));
	}

	@Override
	public void stop() {
		super.stop();
		velocityRequest.withSetPoint(MathConstants.ZERO_DEGREES);
	}

	public Angle2d getAcceleration() {
		return acceleration;
	}

}
