package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.utilcommands.InitExecuteCommand;

import java.util.function.Supplier;

public class ElevatorCommandsBuilder {

	protected final Elevator elevator;

	public ElevatorCommandsBuilder(Elevator elevator) {
		this.elevator = elevator;
	}

	public Command goToPosition(ElevatorMeasure position, ElevatorMeasure tolerance) {
		return elevator.asSubsystemCommand(new InitExecuteCommand(() -> {
			elevator.updateTargetPosition(position);
		}, () -> elevator.goToPosition(position)).until(() -> {
			return elevator.isAtPosition(position, tolerance);
		}), "Go to position: " + position);
	}

	public Command goToPosition(Supplier<ElevatorMeasure> position) {
		return elevator.asSubsystemCommand(new RunCommand(() -> {
			elevator.updateTargetPosition(position.get());
			elevator.goToPosition(position.get());
		}), "Go to position from supplier");
	}

	public Command stop() {
		return elevator.asSubsystemCommand(new InstantCommand(elevator::stop), "stop");
	}

}
