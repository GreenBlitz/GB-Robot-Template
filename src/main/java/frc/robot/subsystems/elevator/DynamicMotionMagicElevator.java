package frc.robot.subsystems.elevator;

import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.IFeedForwardRequest;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.subsystems.arm.DynamicMotionMagicArmCommandsBuilder;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class DynamicMotionMagicElevator extends  Elevator{


    public DynamicMotionMagicElevator(String logPath, ControllableMotor motor,
                                      ElevatorMotorSignals signals,
                                      IRequest<Double> voltageRequest,
                                      double kg,
                                      IDynamicMotionMagicRequest motionMagicRequest
    ) {
        super(logPath, motor, signals, motionMagicRequest, voltageRequest,kg);
    }}


