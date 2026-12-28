package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.angle2d.Angle2d;
import frc.utils.utilcommands.InitExecuteCommand;

import java.util.function.Supplier;

public class DynamicMotionMagicElevatorCommandsBuilder extends ElevatorCommandsBuilder{
    private final DynamicMotionMagicElevator elevator;

    public DynamicMotionMagicElevatorCommandsBuilder(DynamicMotionMagicElevator elevator) {
        super(elevator);
        this.elevator = elevator;
    }

    public Command setTargetPosition(Angle2d position) {
        return elevator.asSubsystemCommand(new InitExecuteCommand(() -> elevator.setTargetPosition(position), () -> {}), "Set target position to: " + position);
    }

    public Command setTargetPosition(Supplier<Angle2d> position) {
        return elevator.asSubsystemCommand(new RunCommand(() -> elevator.setTargetPosition(position.get())), "Set target position by supplier");
    }
    public Command setTargetPositionMeters(
            double targetPositionMeters
    ) {
        return elevator
                .asSubsystemCommand(
                        new InitExecuteCommand(
                                () -> elevator
                                        .setTargetPositionMeters(targetPositionMeters),
                                () -> {},
                                elevator
                        ),
                        "Set Target Position To " + targetPositionMeters + " Meters"
                );
    }
}
