package frc.robot.subsystems.elevator;

public class ElevatorInputs{

    public ElevatorData data = new ElevatorData(34, 0, 0, 0);

    public record ElevatorData(double positionRads, double voltage, double positionMeters, double targetPositionMeters) {

    }

}
