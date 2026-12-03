package frc.robot.subsystems.elevator;

import frc.utils.LoggedNetworkRotation2d;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class ElevatorStateHandler {
    private final Elevator elevator;
    private ElevatorState currentState;
    private final LoggedNetworkNumber elevatorCalibrationPositionFractional = new LoggedNetworkNumber("")
    private ElevatorStateHandler(Elevator elevator){
        this.elevator = elevator;
        currentState = ElevatorState.NEUTRAL;
    }


}
