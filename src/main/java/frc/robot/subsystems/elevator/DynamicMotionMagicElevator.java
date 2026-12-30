package frc.robot.subsystems.elevator;

import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.IFeedForwardRequest;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.subsystems.arm.DynamicMotionMagicArmCommandsBuilder;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class DynamicMotionMagicElevator extends  Elevator{
    public DynamicMotionMagicElevatorCommandsBuilder commandsBuilder;
    private final ControllableMotor motor;
    public IDynamicMotionMagicRequest dynamicMotionMagicRequest;
    public DynamicMotionMagicElevator(String logPath, ControllableMotor motor,
                                      ElevatorMotorSignals signals,
                                      IRequest<Double> voltageRequest,
                                      double kg,
                                      IDynamicMotionMagicRequest motionMagicRequest
    ) {
        super(logPath, motor, signals, motionMagicRequest, voltageRequest,kg);
        this.dynamicMotionMagicRequest = motionMagicRequest;
        this.motor = motor;
    }

    public void changeValues(double newAccelertion,double newVelocity){
    dynamicMotionMagicRequest.withMaxVelocityAPS(Angle2d.fromRotations(newVelocity));
    dynamicMotionMagicRequest.withMaxAccelerationAPSSquared(Angle2d.fromRadians(newAccelertion));
    motor.applyRequest(dynamicMotionMagicRequest);

    }
    public DynamicMotionMagicElevatorCommandsBuilder getDynamicMotionMagicCommandBuilder(){
        return commandsBuilder;
    }

}