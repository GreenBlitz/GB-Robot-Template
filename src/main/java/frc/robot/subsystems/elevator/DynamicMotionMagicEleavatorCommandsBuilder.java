package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.angle2d.Angle2d;
import frc.utils.utilcommands.InitExecuteCommand;

import java.util.function.Supplier;

public class DynamicMotionMagicEleavatorCommandsBuilder extends ElevatorCommandsBuilder {
    private final DynamicMotionMagicElevator Elevator;

    public DynamicMotionMagicEleavatorCommandsBuilder(DynamicMotionMagicElevator elevator) {
        super(elevator);
        this.Elevator = elevator;
    }

    public Command setTargetPosition(Angle2d position) {
        return Elevator.asSubsystemCommand(new InitExecuteCommand(() -> Elevator.setTargetPosition(position), () -> {}), "Set target position to: " + position);
    }

    public Command setTargetPosition(Supplier<Angle2d> position) {
        return Elevator.asSubsystemCommand(new RunCommand(() -> Elevator.setTargetPosition(position.get())), "Set target position by supplier");
    }

    public Command setTargetPosition(Angle2d position, Angle2d maxVelocityAPS, Angle2d maxAccelerationAPSSquared) {
        return Elevator.asSubsystemCommand(
                new InitExecuteCommand(() -> {}, () -> Elevator.setTargetPosition(position)),
                "Set target position with "
                        + maxAccelerationAPSSquared
                        + " acceleration per Second Squared and with "
                        + maxVelocityAPS
                        + " velocity per second to:"
                        + position
        );
    }
}
