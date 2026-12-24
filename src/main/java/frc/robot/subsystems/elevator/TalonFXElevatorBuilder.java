package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.*;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.hardware.simulations.wpilib.ElevatorSimulation;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;

public class TalonFXElevatorBuilder {
	private double signalsFrequency = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	private boolean enableFOC = true;
	private  TalonFXFollowerConfig followerConfig;
	private SysIdRoutine.Config sysConfig;
	private double arbitraryFeedForward;
	private ElavtorSimulationConstants SimulationConstants;
	TalonFXConfiguration config;

	public TalonFXElevatorBuilder(TalonFXConfiguration config) {
		this.config = config;
	}

	public TalonFXElevatorBuilder setSignalFrequency(double frequency) {
		signalsFrequency = frequency;
		return this;
	}

	public TalonFXElevatorBuilder withFOC(boolean enableFOC) {
		this.enableFOC = enableFOC;
		return this;
	}

	public TalonFXElevatorBuilder withStatorCurrentLimit(double limit) {
		config.CurrentLimits.withStatorCurrentLimitEnable(true);
		config.CurrentLimits.StatorCurrentLimit = limit;
		return this;
	}

	public TalonFXElevatorBuilder setInverted(boolean isInverted) {
		config.MotorOutput.Inverted = isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
		return this;
	}

	public TalonFXElevatorBuilder withFollowerConfig(TalonFXFollowerConfig followerConfig) {
		this.followerConfig = followerConfig;
		return this;
	}

	public TalonFXElevatorBuilder withSysIdConfig(SysIdRoutine.Config sysidConfig) {
		sysConfig = sysidConfig;
		return this;
	}

	public TalonFXElevatorBuilder withSlot0Config(Slot0Configs slot0Configs, Slot0Configs simulationConfigs) {
		config.Slot0 = Robot.ROBOT_TYPE.isReal()? simulationConfigs : slot0Configs;
		return this;
	}

	public TalonFXElevatorBuilder withArbitraryFeedForward(double arbitraryFeedForward) {
		this.arbitraryFeedForward = arbitraryFeedForward;
		return this;
	}

	public TalonFXElevatorBuilder withForwardLimit(Angle2d limit) {
		config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
		config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = limit.getRotations();
		return this;
	}

	public TalonFXElevatorBuilder withReverseLimit(Angle2d limit) {
		config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
		config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = limit.getRotations();
		return this;
	}

	public TalonFXElevatorBuilder withSimulationConstants(ElavtorSimulationConstants simulationConstansts) {
		this.SimulationConstants = simulationConstansts;
		return this;
	}

	public TalonFXElevatorBuilder withBrake(boolean brake) {
		config.MotorOutput.NeutralMode = brake? NeutralModeValue.Coast : NeutralModeValue.Brake;
		return this;
	}

	private ElevatorMotorSignals buildSignals(TalonFXMotor motor) {
		Phoenix6AngleSignal velocity = Phoenix6SignalBuilder
			.buildAngleSignal(motor.getDevice().getVelocity(), signalsFrequency, AngleUnit.ROTATIONS, motor.getBusChain());
		return new ElevatorMotorSignals(
			Phoenix6SignalBuilder.buildLatencySignal(
				motor.getDevice().getPosition(),
				motor.getDevice().getVelocity(),
				signalsFrequency,
				AngleUnit.ROTATIONS,
				motor.getBusChain()
			),
			velocity,
			Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getStatorCurrent(), signalsFrequency, motor.getBusChain()),
			Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getMotorVoltage(), signalsFrequency, motor.getBusChain())
		);
	}

	private TalonFXMotor buildMotor(Phoenix6DeviceID id, String logPath) {
		TalonFXMotor motor = new TalonFXMotor(
			logPath,
			id,
			followerConfig,
			sysConfig,
			buildSimulation(SimulationConstants, followerConfig, config.Feedback.RotorToSensorRatio * config.Feedback.SensorToMechanismRatio)
		);
		applyConfig(motor);
		return motor;
	}

	public ElevatorSimulation buildSimulation(
		ElavtorSimulationConstants simulationConstants,
		TalonFXFollowerConfig followerConfigs,
		double gearing
	) {
		if (simulationConstants == null || followerConfigs == null) {
			return null;
		}
		return new ElevatorSimulation(
			new ElevatorSim(
				LinearSystemId.createDCMotorSystem(
					DCMotor.getKrakenX60Foc(followerConfigs.followerIDs.length + 1),
					simulationConstants.momentOfInertiaKgMeterSquared(),
					gearing
				),
				DCMotor.getKrakenX60(followerConfigs.followerIDs.length),
				simulationConstants.minHeightMeters(),
				simulationConstants.maxHeightMeters(),
				simulationConstants.simulateGravity(),
				simulationConstants.startingHeightMeters()
			),
			simulationConstants.drumRadiusMeters(),
			config.Feedback.SensorToMechanismRatio
		);
	}

	public Elevator buildElevator(String logPath, Phoenix6DeviceID id,double kg) {
		TalonFXMotor motor = buildMotor(id, logPath);
		ElevatorMotorSignals signals = buildSignals(motor);
		Phoenix6FeedForwardRequest positionRequest = Phoenix6RequestBuilder.buildMotionMagicRequest(
			new MotionMagicVoltage(signals.position().getLatestValue().getRotations()),
			arbitraryFeedForward,
			enableFOC
		);

		return new Elevator(logPath, motor, signals, positionRequest, buildVoltageRequest(),kg);
	}

	private Phoenix6Request<Double> buildVoltageRequest() {
		return Phoenix6RequestBuilder.buildVoltageOutRequest(new VoltageOut(0), enableFOC);
	}

	private void applyConfig(TalonFXMotor motor) {
		motor.getDevice().getConfigurator().apply(config);
	}

	public VelocityPositionElevator buildVelocityPositionElevator(String logPath, Phoenix6DeviceID id,double kg){
		TalonFXMotor motor = buildMotor(id,logPath);
		ElevatorMotorSignals signals = buildSignals(motor);
		Phoenix6FeedForwardRequest positionRequest = Phoenix6RequestBuilder.buildMotionMagicRequest(
				new MotionMagicVoltage(signals.position().getLatestValue().getRotations()),
				arbitraryFeedForward,
				enableFOC
		);

		Phoenix6VelocityPositionRequest velocityPositionRequest = Phoenix6RequestBuilder.buildVelocityPositionRequest(
				new PositionVoltage(0.0),
				arbitraryFeedForward,
				enableFOC
		);
		return new VelocityPositionElevator(logPath,motor,signals,positionRequest, buildVoltageRequest(),velocityPositionRequest,kg);

	}

	public DynamicMotionMagicElevator buildDynamicMotionMagicElevator(String logPath, Phoenix6DeviceID id,double kg){
		TalonFXMotor motor = buildMotor(id,logPath);
		ElevatorMotorSignals signals = buildSignals(motor);
		Phoenix6FeedForwardRequest positionRequest = Phoenix6RequestBuilder.buildMotionMagicRequest(
				new MotionMagicVoltage(signals.position().getLatestValue().getRotations()),
				arbitraryFeedForward,
				enableFOC
		);

		IDynamicMotionMagicRequest motionMagicRequest = Phoenix6RequestBuilder.buildDynamicMotionMagicRequest(
				new DynamicMotionMagicVoltage(
						ElevatorConstants.MINIMUM_HEIGHT_METERS,
						ElevatorConstants.CRUISE_VELOCITY_METERS_PER_SECOND,
						ElevatorConstants.ACCELERATION_METERS_PER_SECOND_SQUARED
				),
				arbitraryFeedForward,
				enableFOC
		);

		return new DynamicMotionMagicElevator(logPath,motor,signals,positionRequest,buildVoltageRequest(),kg,motionMagicRequest);


	}


}
