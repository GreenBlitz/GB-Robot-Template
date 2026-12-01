package frc.robot.subsystems.mechanism.talonfx;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.interfaces.VelocityPositionRequest;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.Phoenix6FeedForwardRequest;
import frc.robot.hardware.phoenix6.request.Phoenix6Request;
import frc.robot.hardware.phoenix6.request.Phoenix6RequestBuilder;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.hardware.simulations.MechanismSimulation;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmSignals;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;
import frc.robot.subsystems.arm.VelocityPositionArm;
import frc.robot.subsystems.mechanism.*;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerSignals;
import frc.robot.subsystems.roller.VelocityRoller;
import frc.utils.AngleUnit;

/**
 * Staged builder for TalonFX mechanisms. Reach it through {@link MechanismBuilder#withController(Phoenix6DeviceID)}.
 *
 * <ol>
 * <li>{@link NeedsGainsStage}: rollers and bang-bang rollers can be built. {@code withSlotsConfig} moves to the next stage.</li>
 * <li>{@link NeedsMotionMagicStage}: gains are set, so velocity rollers and (velocity-)position arms can be built. {@code withMotionMagic} moves
 * to the next stage.</li>
 * <li>{@link MotionMagicStage}: motion magic constants are set, so motion magic and dynamic arms can be built.</li></ol>
 *
 * Every stage keeps all the optional settings, so they can be set at any point. Stage-moving calls are the only ones that change what the chain
 * can build. Each build reads a snapshot of the settings, so building twice from one chain is harmless.
 */
public final class TalonFXMechanismBuilder {

	private static final double MIN_MOTION_MAGIC_RPS = 0.01;

	// ---- State shared by every stage view ----

	private final MechanismState state = new MechanismState();
	private final Phoenix6DeviceID deviceID;

	private FeedbackConfigs feedbackConfigs = null;
	private TalonFXFollowerConfig followerConfig = new TalonFXFollowerConfig();
	private double signalsFrequency = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	private double arbitraryFeedForward = 0.0;
	private Double statorCurrentLimit = null;
	private Rotation2d forwardSoftwareLimit = null;
	private Rotation2d reverseSoftwareLimit = null;
	private boolean continuousWrap = false;
	private Slot0Configs slots = null;
	private Rotation2d maxVelocityRPS = null;
	private Rotation2d maxAccelerationRPSSquare = null;

	private final NeedsGainsView needsGainsView = new NeedsGainsView();
	private final NeedsMotionMagicView needsMotionMagicView = new NeedsMotionMagicView();
	private final MotionMagicView motionMagicView = new MotionMagicView();

	private TalonFXMechanismBuilder(Phoenix6DeviceID deviceID) {
		this.deviceID = deviceID;
	}

	public static NeedsGainsStage start(Phoenix6DeviceID deviceID) {
		return new TalonFXMechanismBuilder(deviceID).needsGainsView;
	}


	// ---- Views: each implements only the stage it represents, all backed by the fields above ----

	private abstract class TalonFXView<SELF extends CommonMechanismSettings<SELF> & TalonFXSettings<SELF>> extends CommonSettingsView<SELF> implements TalonFXSettings<SELF>
	{

		TalonFXView() {
			super(TalonFXMechanismBuilder.this.state);
		}

		@Override
		public SELF withStatorCurrentLimit(double currentLimit) {
			if (currentLimit > 0) {
				statorCurrentLimit = currentLimit;
			} else {
				MechanismState.warn("Ignoring invalid stator current limit (" + currentLimit + ")");
			}
			return self();
		}

		@Override
		public SELF withFeedbackConfigs(FeedbackConfigs feedbackConfigs) {
			TalonFXMechanismBuilder.this.feedbackConfigs = feedbackConfigs;
			return self();
		}

		@Override
		public SELF withTalonFXFollowerConfig(TalonFXFollowerConfig followerConfig) {
			TalonFXMechanismBuilder.this.followerConfig = followerConfig != null ? followerConfig : new TalonFXFollowerConfig();
			return self();
		}

		@Override
		public SELF withSignalsFrequency(double signalsFrequency) {
			TalonFXMechanismBuilder.this.signalsFrequency = signalsFrequency;
			return self();
		}

		@Override
		public SELF withArbitraryFeedForward(double arbitraryFeedForward) {
			TalonFXMechanismBuilder.this.arbitraryFeedForward = arbitraryFeedForward;
			return self();
		}

		@Override
		public SELF withForwardSoftwareLimit(Rotation2d forwardSoftwareLimit) {
			TalonFXMechanismBuilder.this.forwardSoftwareLimit = forwardSoftwareLimit;
			return self();
		}

		@Override
		public SELF withReverseSoftwareLimit(Rotation2d reverseSoftwareLimit) {
			TalonFXMechanismBuilder.this.reverseSoftwareLimit = reverseSoftwareLimit;
			return self();
		}

		@Override
		public SELF withContinuousWrap() {
			continuousWrap = true;
			return self();
		}

	}

	private final class NeedsGainsView extends TalonFXView<NeedsGainsStage> implements NeedsGainsStage {

		@Override
		public NeedsMotionMagicStage withSlotsConfig(Slot0Configs realSlotsConfig, Slot0Configs simulationSlotsConfig) {
			slots = Robot.ROBOT_TYPE.isSimulation() ? simulationSlotsConfig : realSlotsConfig;
			return needsMotionMagicView;
		}

		@Override
		public Roller buildRoller(String logPath) {
			return createRoller(logPath);
		}

		@Override
		public VelocityRoller buildBangBangVelocityRoller(String logPath, double maxForwardPower, double maxBackwardPower) {
			return createBangBangVelocityRoller(logPath, maxForwardPower, maxBackwardPower);
		}

	}

	private final class NeedsMotionMagicView extends TalonFXView<NeedsMotionMagicStage> implements NeedsMotionMagicStage {

		@Override
		public MotionMagicStage withMotionMagic(Rotation2d maxVelocityRPS, Rotation2d maxAccelerationRPSSquare) {
			TalonFXMechanismBuilder.this.maxVelocityRPS = positiveOrMinimum(maxVelocityRPS, "velocity");
			TalonFXMechanismBuilder.this.maxAccelerationRPSSquare = positiveOrMinimum(maxAccelerationRPSSquare, "acceleration");
			return motionMagicView;
		}

		@Override
		public Roller buildRoller(String logPath) {
			return createRoller(logPath);
		}

		@Override
		public VelocityRoller buildBangBangVelocityRoller(String logPath, double maxForwardPower, double maxBackwardPower) {
			return createBangBangVelocityRoller(logPath, maxForwardPower, maxBackwardPower);
		}

		@Override
		public VelocityRoller buildVelocityRoller(String logPath) {
			return createVelocityRoller(logPath);
		}

		@Override
		public Arm buildArm(String logPath) {
			return createArm(logPath);
		}

		@Override
		public VelocityPositionArm buildVelocityPositionArm(String logPath) {
			return createVelocityPositionArm(logPath);
		}

	}

	private final class MotionMagicView extends TalonFXView<MotionMagicStage> implements MotionMagicStage {

		@Override
		public Roller buildRoller(String logPath) {
			return createRoller(logPath);
		}

		@Override
		public VelocityRoller buildBangBangVelocityRoller(String logPath, double maxForwardPower, double maxBackwardPower) {
			return createBangBangVelocityRoller(logPath, maxForwardPower, maxBackwardPower);
		}

		@Override
		public VelocityRoller buildVelocityRoller(String logPath) {
			return createVelocityRoller(logPath);
		}

		@Override
		public Arm buildArm(String logPath) {
			return createArm(logPath);
		}

		@Override
		public VelocityPositionArm buildVelocityPositionArm(String logPath) {
			return createVelocityPositionArm(logPath);
		}

		@Override
		public Arm buildMotionMagicArm(String logPath) {
			return createMotionMagicArm(logPath);
		}

		@Override
		public DynamicMotionMagicArm buildDynamicArm(String logPath) {
			return createDynamicArm(logPath);
		}

	}

	private static Rotation2d positiveOrMinimum(Rotation2d value, String name) {
		// Written as "not >=" so a NaN is caught too
		if (value != null && value.getRotations() >= MIN_MOTION_MAGIC_RPS) {
			return value;
		}
		MechanismState.warn("Invalid motion magic " + name + " (" + value + "), raised to a minimum");
		return Rotation2d.fromRotations(MIN_MOTION_MAGIC_RPS);
	}


	// ---- Rollers ----

	private Roller createRoller(String logPath) {
		TalonFXMotor motor = buildRollerMotor(logPath);
		return new Roller(logPath, motor, buildRollerSignals(motor), buildVoltageRequest());
	}

	private VelocityRoller createVelocityRoller(String logPath) {
		TalonFXMotor motor = buildRollerMotor(logPath);
		RollerSignals signals = buildRollerSignals(motor);

		Phoenix6FeedForwardRequest velocityRequest = Phoenix6RequestBuilder
			.buildVelocityVoltageRequest(new VelocityVoltage(0), arbitraryFeedForward, true);

		return new VelocityRoller(logPath, motor, signals, buildVoltageRequest(), velocityRequest);
	}

	private VelocityRoller createBangBangVelocityRoller(String logPath, double maxForwardPower, double maxBackwardPower) {
		TalonFXMotor motor = buildRollerMotor(logPath);
		RollerSignals signals = buildRollerSignals(motor);

		Phoenix6Request<Rotation2d> velocityRequest = Phoenix6RequestBuilder
			.buildBangBangRequest(signals.velocity()::getLatestValue, maxForwardPower, maxBackwardPower, true);

		return new VelocityRoller(logPath, motor, signals, buildVoltageRequest(), velocityRequest);
	}


	// ---- Arms ----

	private Arm createArm(String logPath) {
		TalonFXMotor motor = buildArmMotor(logPath);
		ArmSignals signals = buildArmSignals(motor);

		Phoenix6FeedForwardRequest positionRequest = Phoenix6RequestBuilder
			.buildVelocityPositionRequest(new PositionVoltage(startRotations(signals)), arbitraryFeedForward, true);

		return new Arm(logPath, motor, signals, buildVoltageRequest(), buildCurrentRequest(), positionRequest, slots.kG);
	}

	private VelocityPositionArm createVelocityPositionArm(String logPath) {
		TalonFXMotor motor = buildArmMotor(logPath);
		ArmSignals signals = buildArmSignals(motor);

		VelocityPositionRequest velocityPositionRequest = Phoenix6RequestBuilder
			.buildVelocityPositionRequest(new PositionVoltage(startRotations(signals)), arbitraryFeedForward, true);

		return new VelocityPositionArm(logPath, motor, signals, buildVoltageRequest(), buildCurrentRequest(), velocityPositionRequest, slots.kG);
	}

	private Arm createMotionMagicArm(String logPath) {
		TalonFXMotor motor = buildArmMotor(logPath);
		ArmSignals signals = buildArmSignals(motor);

		Phoenix6FeedForwardRequest positionRequest = Phoenix6RequestBuilder
			.buildMotionMagicRequest(new MotionMagicVoltage(startRotations(signals)), arbitraryFeedForward, true);

		return new Arm(logPath, motor, signals, buildVoltageRequest(), buildCurrentRequest(), positionRequest, slots.kG);
	}

	private DynamicMotionMagicArm createDynamicArm(String logPath) {
		TalonFXMotor motor = buildArmMotor(logPath);
		ArmSignals signals = buildArmSignals(motor);

		IDynamicMotionMagicRequest positionRequest = Phoenix6RequestBuilder.buildDynamicMotionMagicRequest(
			new DynamicMotionMagicVoltage(startRotations(signals), maxVelocityRPS.getRotations(), maxAccelerationRPSSquare.getRotations()),
			arbitraryFeedForward,
			true
		);

		return new DynamicMotionMagicArm(
			logPath,
			motor,
			signals,
			buildVoltageRequest(),
			buildCurrentRequest(),
			positionRequest,
			maxAccelerationRPSSquare,
			maxVelocityRPS,
			slots.kG
		);
	}


	// ---- Internals ----

	private double startRotations(ArmSignals signals) {
		return signals.position().getLatestValue().getRotations();
	}

	/** A fresh configuration every time, built from the current settings, so no build can leak state into another. */
	private TalonFXConfiguration createConfiguration() {
		TalonFXConfiguration config = new TalonFXConfiguration();

		config.MotorOutput.Inverted = state.inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
		if (state.brake) {
			config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
		}

		if (state.currentLimit != null) {
			config.CurrentLimits.SupplyCurrentLimitEnable = true;
			config.CurrentLimits.SupplyCurrentLimit = state.currentLimit;
		}
		if (statorCurrentLimit != null) {
			config.CurrentLimits.StatorCurrentLimitEnable = true;
			config.CurrentLimits.StatorCurrentLimit = statorCurrentLimit;
		}

		if (feedbackConfigs != null) {
			config.Feedback = feedbackConfigs;
		} else {
			config.Feedback.SensorToMechanismRatio = state.gearRatio;
		}

		if (slots != null) {
			config.Slot0 = slots;
		}
		if (forwardSoftwareLimit != null) {
			config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forwardSoftwareLimit.getRotations();
			config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
		}
		if (reverseSoftwareLimit != null) {
			config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverseSoftwareLimit.getRotations();
			config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
		}
		if (continuousWrap) {
			config.ClosedLoopGeneral.ContinuousWrap = true;
		}
		if (maxVelocityRPS != null && maxAccelerationRPSSquare != null) {
			config.MotionMagic.MotionMagicCruiseVelocity = maxVelocityRPS.getRotations();
			config.MotionMagic.MotionMagicAcceleration = maxAccelerationRPSSquare.getRotations();
		}

		return config;
	}

	private int motorCount() {
		return followerConfig.followerIDs.length + 1;
	}

	private double totalGearing(TalonFXConfiguration configuration) {
		return configuration.Feedback.RotorToSensorRatio * configuration.Feedback.SensorToMechanismRatio;
	}

	private TalonFXMotor buildRollerMotor(String logPath) {
		TalonFXConfiguration configuration = createConfiguration();
		MechanismSimulation simulation = state.buildRollerSimulation(DCMotor.getKrakenX60(motorCount()), totalGearing(configuration));
		return buildMotor(logPath, configuration, simulation);
	}

	private TalonFXMotor buildArmMotor(String logPath) {
		TalonFXConfiguration configuration = createConfiguration();
		MechanismSimulation simulation = state.buildArmSimulation(DCMotor.getKrakenX60Foc(motorCount()), totalGearing(configuration));
		return buildMotor(logPath, configuration, simulation);
	}

	private TalonFXMotor buildMotor(String logPath, TalonFXConfiguration configuration, MechanismSimulation simulation) {
		TalonFXMotor motor = new TalonFXMotor(logPath, deviceID, followerConfig, state.sysIdRoutineConfig, simulation);
		motor.applyConfiguration(configuration);
		return motor;
	}

	private Phoenix6Request<Double> buildVoltageRequest() {
		return Phoenix6RequestBuilder.buildVoltageOutRequest(new VoltageOut(0), true);
	}

	private Phoenix6Request<Double> buildCurrentRequest() {
		return Phoenix6RequestBuilder.buildTorqueCurrentFOCRequest(new TorqueCurrentFOC(0));
	}

	private RollerSignals buildRollerSignals(TalonFXMotor motor) {
		Phoenix6AngleSignal velocity = buildVelocitySignal(motor);
		return new RollerSignals(buildVoltageSignal(motor), buildStatorCurrentSignal(motor), velocity, buildPositionSignal(motor, velocity));
	}

	private ArmSignals buildArmSignals(TalonFXMotor motor) {
		Phoenix6AngleSignal velocity = buildVelocitySignal(motor);
		return new ArmSignals(
			buildVoltageSignal(motor),
			buildStatorCurrentSignal(motor),
			Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getTorqueCurrent(), signalsFrequency, motor.getBusChain()),
			velocity,
			buildPositionSignal(motor, velocity)
		);
	}

	private InputSignal<Double> buildVoltageSignal(TalonFXMotor motor) {
		return Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getMotorVoltage(), signalsFrequency, motor.getBusChain());
	}

	private InputSignal<Double> buildStatorCurrentSignal(TalonFXMotor motor) {
		return Phoenix6SignalBuilder.buildDoubleSignal(motor.getDevice().getStatorCurrent(), signalsFrequency, motor.getBusChain());
	}

	private Phoenix6AngleSignal buildVelocitySignal(TalonFXMotor motor) {
		return Phoenix6SignalBuilder
			.buildAngleSignal(motor.getDevice().getVelocity(), signalsFrequency, AngleUnit.ROTATIONS, motor.getBusChain());
	}

	private InputSignal<Rotation2d> buildPositionSignal(TalonFXMotor motor, Phoenix6AngleSignal velocity) {
		return Phoenix6SignalBuilder.buildLatencySignalWithoutRegisteringSlope(
			motor.getDevice().getPosition(),
			velocity.getSignal(),
			signalsFrequency,
			AngleUnit.ROTATIONS,
			motor.getBusChain()
		);
	}

}
