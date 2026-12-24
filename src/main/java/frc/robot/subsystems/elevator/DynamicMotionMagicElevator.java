package frc.robot.subsystems.elevator;

import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.IFeedForwardRequest;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.subsystems.arm.DynamicMotionMagicArmCommandsBuilder;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class DynamicMotionMagicElevator extends  Elevator{

    private final IDynamicMotionMagicRequest dynamicMotionMagicRequest;


    public DynamicMotionMagicElevator(String logPath, ControllableMotor motor,
                                      ElevatorMotorSignals signals,
                                      IFeedForwardRequest positionRequest,
                                      IRequest<Double> voltageRequest,
                                      double kg,
                                      IDynamicMotionMagicRequest motionMagicRequest
    ) {

        super(logPath, motor, signals, positionRequest, voltageRequest,kg);
        this.dynamicMotionMagicRequest = motionMagicRequest;
    }

    public void setTargetPosition(Angle2d target, Angle2d acceleration, Angle2d velocity) {
        dynamicMotionMagicRequest.withSetPoint(target);
        dynamicMotionMagicRequest.withMaxAccelerationAPSSquared(acceleration);
        dynamicMotionMagicRequest.withMaxVelocityAPS(velocity);
        motor.applyRequest(dynamicMotionMagicRequest);

    }


}
