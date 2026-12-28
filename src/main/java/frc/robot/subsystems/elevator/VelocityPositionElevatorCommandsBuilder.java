package frc.robot.subsystems.elevator;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.utils.angle2d.Angle2d;

public class VelocityPositionElevatorCommandsBuilder extends ElevatorCommandsBuilder{
    VelocityPositionElevator elevator;
    public VelocityPositionElevatorCommandsBuilder(VelocityPositionElevator elevator) {
        super(elevator);
        this.elevator = elevator;
    }

    public Command setPositionVelocity(Angle2d targetPosition, Angle2d targetVelocity){
        return elevator.asSubsystemCommand(new InstantCommand(()->setPositionVelocity(targetPosition, targetVelocity)),"set Position Velocity to" + targetPosition + "at" + targetVelocity +"speed");
    }

    public Command setTargetPosition(Angle2d targetPosition){
        return elevator.asSubsystemCommand(new InstantCommand(()->setTargetPosition(targetPosition)),"set target position to" + targetPosition);
    }
}
