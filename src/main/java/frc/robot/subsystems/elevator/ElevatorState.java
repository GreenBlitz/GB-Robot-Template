package frc.robot.subsystems.elevator;

import frc.robot.RobotConstants;

public enum ElevatorState {
    CALIBRATE(ElevatorMeasure.createFromFractional(Double.NaN)),
    DOWN(ElevatorMeasure.createFromFractional(0)),
    CORAL_1(ElevatorMeasure.createFromFractional(RobotConstants.elevatorHeightsToPutCoral.get(0))),
    CORAL_2(ElevatorMeasure.createFromFractional(RobotConstants.elevatorHeightsToPutCoral.get(1))),
    CORAL_3(ElevatorMeasure.createFromFractional(RobotConstants.elevatorHeightsToPutCoral.get(2)));

    public final ElevatorMeasure position;
    ElevatorState(ElevatorMeasure position){
        this.position=position;
    }
    public ElevatorMeasure getPosition(){
        return position;
    }

}
