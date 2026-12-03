package frc.robot.subsystems.elevator;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.interfaces.VelocityPositionRequest;

public class VelocityPositionElevator extends Elevator {
    private VelocityPositionRequest velocityPositionRequest;
    private Rotation2d defaultRPS;
    public VelocityPositionElevator(		String logPath,
                                            ControllableMotor motor,
                                            InputSignal<Double> voltageSignal,
                                            InputSignal<Double> currentSignal,
                                            InputSignal<Rotation2d> positionSignal,
                                            InputSignal<Rotation2d> velocitySignal,
                                            ElevatorPhysicalProperties physicalProperties,
                                            VelocityPositionRequest velocityPositionRequest,
                                            ElevatorMeasure defaultVelocityChangePerSecond
    ){
        super(logPath, motor, voltageSignal, currentSignal, positionSignal, velocitySignal, physicalProperties);
        this.velocityPositionRequest=velocityPositionRequest;
        this.defaultRPS=physicalProperties.convertFractionalDisplacementToMotorRotation(physicalProperties.getFractionalHeight(defaultVelocityChangePerSecond));
    }

    public void setDefaultRPS(ElevatorMeasure defaultVelocityChangePerSecond){
        this.defaultRPS=physicalProperties.convertFractionalDisplacementToMotorRotation(physicalProperties.getFractionalHeight(defaultVelocityChangePerSecond));
    }

    @Override
    protected void motorGoToPosition(Rotation2d position) {
        motorGoToPosition(position,defaultRPS);
    }
    private void motorGoToPosition(Rotation2d position, Rotation2d rps) {
        motor.applyRequest(velocityPositionRequest.setVelocity(rps).withSetPoint(position));
    }
    public void motorGoToPosition(ElevatorMeasure position, ElevatorMeasure changePerSecond){
        motorGoToPosition(physicalProperties.convertFractionalHeightToMotorPosition(physicalProperties.getFractionalHeight(position)),physicalProperties.convertFractionalDisplacementToMotorRotation(physicalProperties.getFractionalHeight(changePerSecond)));
    }

}
