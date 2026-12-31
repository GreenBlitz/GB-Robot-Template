package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import frc.utils.angle2d.Angle2d;
import frc.utils.utilcommands.InitExecuteCommand;


public class DynamicMotionMagicElevatorCommandsBuilder extends ElevatorCommandsBuilder {

	private final DynamicMotionMagicElevator elevator;

	public DynamicMotionMagicElevatorCommandsBuilder(DynamicMotionMagicElevator elevator) {
		super(elevator);
		this.elevator = elevator;
	}

	public Command setTargetPositionMeters(double targetMeters, double wheelDiameters, double maxAcceleration, double maxVelocity) {
		return elevator.asSubsystemCommand(
			new InitExecuteCommand(() -> elevator.setTargetPositionMeters(targetMeters), () -> {}, elevator),
			"Set Target Position To "
				+ targetMeters
				+ " Meters with"
				+ maxAcceleration
				+ "max acceleration and"
				+ maxVelocity
				+ "max Acceleration"
		);
	}

	public Command setTargetPosition(Angle2d targetAngle, double maxAcceleration, double maxVelocity) {
		return elevator.asSubsystemCommand(
			new InitExecuteCommand(() -> elevator.newPositionAngle(targetAngle, maxAcceleration, maxVelocity), () -> {}, elevator),
			"Set Target Position To "
				+ targetAngle.getRotations()
				+ "rotations Meters with"
				+ maxAcceleration
				+ "max acceleration and"
				+ maxVelocity
				+ "max Acceleration"
		);
	}

}
