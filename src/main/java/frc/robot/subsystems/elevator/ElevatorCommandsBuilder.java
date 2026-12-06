package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.utilcommands.InitExecuteCommand;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public class ElevatorCommandsBuilder {

	protected final Elevator elevator;
	private final String logPath;

	public ElevatorCommandsBuilder(Elevator elevator, String logPath) {
		this.elevator = elevator;
		this.logPath = logPath;
	}

	public Command goToPosition(ElevatorMeasure position, ElevatorMeasure tolerance) {
		return elevator.asSubsystemCommand(new InitExecuteCommand(() -> {
			elevator.updateTargetPosition(position);
		}, () -> elevator.goToPosition(position)).until(() -> {
			return elevator.isAtPosition(position, tolerance);
		}), "Go to position: " + position);
	}

	public Command goToPosition(Supplier<ElevatorMeasure> position) {
		return new ParallelCommandGroup(new RunCommand(()->{Logger.recordOutput(logPath+"/supplierPosition",position.get().value);}),elevator.asSubsystemCommand(new RunCommand(() -> {
			elevator.updateTargetPosition(position.get());
			elevator.goToPosition(position.get());
		}), "Go to position from supplier"));
	}

	public Command stop() {
		return elevator.asSubsystemCommand(new InstantCommand(elevator::stop), "stop");
	}

}
