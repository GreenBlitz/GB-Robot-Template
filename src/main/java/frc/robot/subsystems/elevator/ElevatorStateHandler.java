package frc.robot.subsystems.elevator;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import frc.utils.LoggedNetworkRotation2d;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ElevatorStateHandler {
    private final Elevator elevator;
    private ElevatorState currentState;
    private final LoggedNetworkNumber elevatorCalibrationPositionFractional = new LoggedNetworkNumber("",0);
    private static final ElevatorMeasure defaultElevatorTolerance = ElevatorMeasure.createFromPhysical(Units.Centimeters.of(5));
    private final String logPath;
    private ElevatorStateHandler(Elevator elevator, String logPath){
        this.elevator = elevator;
        currentState = ElevatorState.DOWN;
        this.logPath=logPath+"/ElevatorStateHandler";
    }
    private Command calibrate(){
        return elevator.getCommandsBuilder().goToPosition(
                ()->ElevatorMeasure.createFromFractional(elevatorCalibrationPositionFractional.get())
        );
    }

    public Command setState(ElevatorState state){
        Command command = switch (state){
            case CALIBRATE -> calibrate();
            default -> elevator.getCommandsBuilder().goToPosition(state::getPosition);
        };
        return new ParallelCommandGroup(
                new InstantCommand(()-> Logger.recordOutput(logPath+"currentState",currentState.name())),
                new InstantCommand(()->currentState=state),
                command
        );

    }


}
