package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.RobotType;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.*;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.hardware.simulations.wpilib.ElevatorSimulation;
import frc.utils.AngleUnit;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;

import static frc.robot.subsystems.elevator.ElevatorConstants.DRUM_DIAMETER_METERS;
import static frc.robot.subsystems.elevator.ElevatorConstants.MINIMUM_HEIGHT_METERS;


public class TalonFXElavtorBuilder {
    public double signalsFrequency = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
    public boolean enableFOC = true;
    public TalonFXFollowerConfig followerConfig;
    public SysIdRoutine.Config sysConfig;
    public FeedbackConfigs feedbackConfigs;
    private double arbitraryFeedForward;
    private ElavtorSimulationConstants SimulationConstants;
    TalonFXConfiguration config;
    IDynamicMotionMagicRequest positionRequest;


    public TalonFXElavtorBuilder(TalonFXConfiguration config){
        this.config=config;
    }
    public TalonFXElavtorBuilder setSignalfrequncy(double frequncy){
        signalsFrequency = frequncy;
        return this;
    }

    public TalonFXElavtorBuilder withFOC(boolean withFOC){
        enableFOC = withFOC;
        return this;
    }

    public TalonFXElavtorBuilder StatorCurrentLimit(double limit){
        config.CurrentLimits.withStatorCurrentLimitEnable(true);
        config.CurrentLimits.StatorCurrentLimit = limit;
        return this;
    }

    public TalonFXElavtorBuilder setInverted(boolean inverted){
        if(inverted){
            config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
        }else {
            config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
        }
        return this;
    }

    public TalonFXElavtorBuilder setFollowerConfig(TalonFXFollowerConfig followerConfig){
        this.followerConfig = followerConfig;
        return this;
    }

    public TalonFXElavtorBuilder setSysidConfig(SysIdRoutine.Config sysidConfig){
        sysConfig = sysidConfig;
        return this;
    }

    public TalonFXElavtorBuilder FeedbackConfigs(FeedbackConfigs configs){
        FeedbackConfigs(configs);
        return this;
    }

    public TalonFXElavtorBuilder Slot0Config(Slot0Configs slot0Configs,Slot0Configs simulationConfigs){
        if(Robot.ROBOT_TYPE == RobotType.REAL){
            config.Slot0 = slot0Configs;
        }else {
            config.Slot0 = simulationConfigs;
        }
        return this;
    }

    public TalonFXElavtorBuilder withArbitraryFeedForward(double arbitraryFeedForward){
        this.arbitraryFeedForward = arbitraryFeedForward;
        return this;
    }

    public TalonFXElavtorBuilder setForwardLimit(Angle2d limit){
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = limit.getRotations();
        return this;
    }

    public TalonFXElavtorBuilder setBackwardsLimit(Angle2d limit){
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = limit.getRotations();
        return this;

    }

    public TalonFXElavtorBuilder setSimulationConstansts(ElavtorSimulationConstants simulationConstansts){
        this.SimulationConstants = simulationConstansts;
        return this;
    }

    public TalonFXElavtorBuilder continusWarp(){
        config.ClosedLoopGeneral.ContinuousWrap = true;
        return this;
    }

    public TalonFXElavtorBuilder withBrake(boolean brake){
        if (brake){
            config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        }else {
            config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        }
        return this;
    }
    private ElevatorMotorSignals buildSignals(TalonFXMotor motor) {
        Phoenix6AngleSignal velocity = Phoenix6SignalBuilder
                .buildAngleSignal(motor.getDevice().getVelocity(), signalsFrequency, AngleUnit.ROTATIONS, motor.getBusChain());
        return new ElevatorMotorSignals(
                Phoenix6SignalBuilder.buildLatencySignalWithoutRegisteringSlope(motor.getDevice().getPosition(),motor.getDevice().getPosition(),signalsFrequency,AngleUnit.ROTATIONS,motor.getBusChain()),
                velocity,
                Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getMotorVoltage(), signalsFrequency, motor.getBusChain()),
                Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getMotorStallCurrent(), signalsFrequency, motor.getBusChain())


        );
    }

    private TalonFXMotor motorBuilder(Phoenix6DeviceID id,String logPath){
        return new TalonFXMotor(logPath,id,followerConfig,sysConfig,
                buildSimulation(
                        SimulationConstants,followerConfig,config.Feedback.RotorToSensorRatio * config.Feedback.SensorToMechanismRatio)
                );
    }

    public ElevatorSimulation buildSimulation(
            ElavtorSimulationConstants simulationConstants,
            TalonFXFollowerConfig followerConfigs,
            double gearing
    )
    {
        if (simulationConstants == null){
            return null;
        }
        return new ElevatorSimulation(
                new ElevatorSim(
                LinearSystemId.createDCMotorSystem(
                        DCMotor.getKrakenX60Foc(followerConfigs.followerIDs.length + 1),
                        simulationConstants.momentOfInertiaKgMeterSquared(),
                        gearing
                ),DCMotor.getKrakenX60(followerConfigs.followerIDs.length),simulationConstants.minHeightMeters(),simulationConstants.maxHeightMeters(),simulationConstants.simulateGravity(),simulationConstants.startingHeightMeters(),simulationConstants.measurementStdDevs()),simulationConstants.drumRadiusMeters(),config.Feedback.SensorToMechanismRatio);
    }
    public Elevator buildElevator(String logPath,Phoenix6DeviceID id){
        TalonFXMotor motor = motorBuilder(id,logPath);
        ElevatorMotorSignals signals = buildSignals(motor);
        Phoenix6FeedForwardRequest positionRequest = Phoenix6RequestBuilder.buildMotionMagicRequest(
                new MotionMagicVoltage(signals.position().getLatestValue().getRotations()),
                arbitraryFeedForward,
                enableFOC
        );
        IDynamicMotionMagicRequest motionMagicRequest = Phoenix6RequestBuilder.buildDynamicMotionMagicRequest(new DynamicMotionMagicVoltage(MINIMUM_HEIGHT_METERS,ElevatorConstants.CRUISE_VELOCITY_METERS_PER_SECOND,ElevatorConstants.CRUISE_VELOCITY_METERS_PER_SECOND),arbitraryFeedForward,enableFOC);

        return new Elevator(logPath,motor,signals,motionMagicRequest,buildCurrentRequest());
    }
    private Phoenix6Request<Double> buildCurrentRequest() {
        return Phoenix6RequestBuilder.buildTorqueCurrentFOCRequest(new TorqueCurrentFOC(0));
    }


}
