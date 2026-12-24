package frc.robot.subsystems.elevator;

import frc.constants.MathConstants;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IFeedForwardRequest;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.hardware.interfaces.VelocityPositionRequest;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class VelocityPositionElevator extends Elevator{

    private final VelocityPositionRequest velocityPositionRequest;

    public VelocityPositionElevator(String logPath, ControllableMotor motor, ElevatorMotorSignals signals, IFeedForwardRequest positionRequest, IRequest<Double> voltageRequest,VelocityPositionRequest velocityPositionRequest,double kg) {
        super(logPath, motor, signals, positionRequest, voltageRequest,kg);
        this.velocityPositionRequest = velocityPositionRequest;
    }

    public void setTargetPositionVelocity(Angle2d targetPosition, Angle2d targetVelocity) {
        velocityPositionRequest.withSetPoint(targetPosition);
        velocityPositionRequest.setVelocity(targetVelocity);
        motor.applyRequest(velocityPositionRequest);
    }

    @Override
    public void setTargetPosition(Angle2d targetPosition) {
        setTargetPositionVelocity(targetPosition, MathConstants.ZERO_DEGREES);
    }

    public void log() {
        Logger.recordOutput(getLogPath() + "/TargetVelocity", velocityPositionRequest.getVelocityAPS());
    }

}
