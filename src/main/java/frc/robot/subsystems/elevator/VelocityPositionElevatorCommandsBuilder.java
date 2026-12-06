package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.utils.utilcommands.InitExecuteCommand;

import java.util.function.Supplier;

public class VelocityPositionElevatorCommandsBuilder extends ElevatorCommandsBuilder{

    protected VelocityPositionElevator velocityPositionElevator;

    public VelocityPositionElevatorCommandsBuilder(VelocityPositionElevator elevator, String logPath){
        super(elevator, logPath);
        this.velocityPositionElevator =elevator;
    }

    public Command goToPosition(ElevatorMeasure position,ElevatorMeasure velocity,ElevatorMeasure tolerance) {
        return velocityPositionElevator.asSubsystemCommand(new InitExecuteCommand(() -> {
            velocityPositionElevator.updateTargetPosition(position);
        }, () -> velocityPositionElevator.goToPosition(position, velocity)).until(() -> {
            return velocityPositionElevator.isAtPosition(position, tolerance);
        }), "Go to position: " + position+" with velocity: "+velocity);
    }

    public Command goToPosition(Supplier<ElevatorMeasure> position, Supplier<ElevatorMeasure> velocity) {
        return velocityPositionElevator.asSubsystemCommand(new RunCommand(() -> {
            velocityPositionElevator.updateTargetPosition(position.get());
            velocityPositionElevator.goToPosition(position.get(),velocity.get());
        }), "Go to position from supplier with velocity from supplier");
    }



}
