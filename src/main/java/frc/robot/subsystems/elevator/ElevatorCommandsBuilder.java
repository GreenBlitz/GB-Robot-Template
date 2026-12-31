package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.angle2d.Angle2d;
import frc.utils.utilcommands.InitExecuteCommand;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class ElevatorCommandsBuilder {

	private final Elevator elevator;

	public ElevatorCommandsBuilder(Elevator elevator) {
		this.elevator = elevator;
	}

	public Command setPower(double power) {
		return elevator.asSubsystemCommand(new RunCommand(() -> elevator.setPower(power)), "Set power to " + power);
	}

	public Command setPowerBySupplier(Supplier<Double> powerSupplier) {
		return elevator.asSubsystemCommand(new RunCommand(() -> elevator.setPower(powerSupplier.get())), "Set power by Supplier");
	}

	public Command setVoltage(double voltage) {
		return elevator.asSubsystemCommand(new RunCommand(() -> elevator.setVoltage(voltage)), "Set voltage to " + voltage);
	}

	public Command setVoltageBySupplier(Supplier<Double> voltageSupplier) {
		return elevator.asSubsystemCommand(new RunCommand(() -> elevator.setVoltage(voltageSupplier.get())), "Set voltage by Supplier");
	}

	public Command setTargetPositionMeters(double targetPositionMeters) {
		return elevator.asSubsystemCommand(
			new InitExecuteCommand(() -> elevator.setTargetPositionMeters(targetPositionMeters), () -> {}, elevator),
			"Set Target Position To " + targetPositionMeters + " Meters"
		);
	}

	public Command setTargetPositionAngle(Angle2d targetAngle) {
		return elevator.asSubsystemCommand(
			new InitExecuteCommand(() -> elevator.setTargetPosition(targetAngle), () -> {}, elevator),
			"Set Target Position To " + targetAngle
		);
	}

	public Command stayInPlace() {
		return elevator.asSubsystemCommand(new InitExecuteCommand(elevator::stayInPlace, () -> {}, elevator), "Stay in place");
	}

	public Command stop() {
		return elevator.asSubsystemCommand(new RunCommand(elevator::stop), "Stop");
	}

}
