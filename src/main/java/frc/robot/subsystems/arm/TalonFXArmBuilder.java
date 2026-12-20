package frc.robot.subsystems.arm;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.interfaces.IDynamicMotionMagicRequest;
import frc.robot.hardware.interfaces.VelocityPositionRequest;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.Phoenix6FeedForwardRequest;
import frc.robot.hardware.phoenix6.request.Phoenix6Request;
import frc.robot.hardware.phoenix6.request.Phoenix6RequestBuilder;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.hardware.simulations.wpilib.SingleJointedArmSimulation;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.SingleJointedArmSim;

public class TalonFXArmBuilder {

  private final TalonFXConfiguration config;
  private TalonFXFollowerConfig talonFXFollowerConfig = new TalonFXFollowerConfig();
  private SysIdRoutine.Config sysIdRoutineConfig = new SysIdRoutine.Config();
  private double signalsFrequency = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
  private double arbitraryFeedForward = 0.0;
  private ArmSimulationConstants simulationConstants = null;
  private LinearSystem<N2, N1, N2> armModel = null;
  private DCMotor gearBox = DCMotor.getKrakenX60Foc(1);
  private boolean enableFOC = true;
  private Double simulationGearing;

  public TalonFXArmBuilder() {
    this.config = new TalonFXConfiguration();
  }

  public TalonFXArmBuilder withSupplyCurrentLimit(double currentLimit) {
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = currentLimit;
    return this;
  }

  public TalonFXArmBuilder withDisableFOC() {
    enableFOC = false;
    return this;
  }

  public TalonFXArmBuilder withStatorCurrentLimit(double currentLimit) {
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = currentLimit;
    return this;
  }

  public TalonFXArmBuilder withInverted(boolean isInverted) {
    config.MotorOutput.Inverted =
        isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    return this;
  }

  public TalonFXArmBuilder withTalonFXFollowerConfig(TalonFXFollowerConfig followerConfig) {
    this.talonFXFollowerConfig = followerConfig;
    gearBox = DCMotor.getKrakenX60Foc(followerConfig.followerIDs.length + 1);
    updatePhysicalSimulationModel();
    return this;
  }

  public TalonFXArmBuilder withSysIdRoutineConfig(SysIdRoutine.Config sysIdRoutineConfig) {
    this.sysIdRoutineConfig = sysIdRoutineConfig;
    return this;
  }

  public TalonFXArmBuilder withFeedbackConfigs(FeedbackConfigs feedbackConfigs) {
    this.config.Feedback = feedbackConfigs;
    return this;
  }

  public TalonFXArmBuilder withSlotsConfig(
      Slot0Configs realSlotsConfig, Slot0Configs simulationSlotsConfig) {
    this.config.Slot0 = Robot.ROBOT_TYPE.isSimulation() ? simulationSlotsConfig : realSlotsConfig;
    this.simulationGearing = null;
    this.armModel =
        Models.singleJointedArmFromSysId(simulationSlotsConfig.kV, simulationSlotsConfig.kA);
    return this;
  }

  public TalonFXArmBuilder withSignalsFrequency(double signalsFrequency) {
    this.signalsFrequency = signalsFrequency;
    return this;
  }

  public TalonFXArmBuilder withArbitraryFeedForward(double arbitraryFeedForward) {
    this.arbitraryFeedForward = arbitraryFeedForward;
    return this;
  }

  public TalonFXArmBuilder withForwardSoftwareLimit(Angle2d forwardSoftwareLimit) {
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forwardSoftwareLimit.getRotations();
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    return this;
  }

  public TalonFXArmBuilder withReverseSoftwareLimit(Angle2d reverseSoftwareLimit) {
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverseSoftwareLimit.getRotations();
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    return this;
  }

  public TalonFXArmBuilder withSimulationConstants(ArmSimulationConstants simulationConstants) {
    this.simulationConstants = simulationConstants;
    updatePhysicalSimulationModel();
    return this;
  }

  public TalonFXArmBuilder withSimulationFromPhysicalConstants(double gearing) {
    this.simulationGearing = gearing;
    updatePhysicalSimulationModel();
    return this;
  }

  private void updatePhysicalSimulationModel() {
    if (simulationConstants != null && simulationGearing != null) {
      armModel =
          Models.singleJointedArmFromPhysicalConstants(
              gearBox, simulationConstants.momentOfInertiaKgMeterSquared(), simulationGearing);
    }
  }

  public TalonFXArmBuilder withContinuesWrap() {
    config.ClosedLoopGeneral.ContinuousWrap = true;
    return this;
  }

  public TalonFXArmBuilder withBrake() {
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    return this;
  }

  public DynamicMotionMagicArm buildDynamicMotionMagicArm(
      String logPath,
      Phoenix6DeviceID deviceID,
      Angle2d maxVelocityAPS,
      Angle2d maxAccelerationAPSSquared) {
    config.MotionMagic.MotionMagicCruiseVelocity = maxVelocityAPS.getRotations();
    config.MotionMagic.MotionMagicAcceleration = maxAccelerationAPSSquared.getRotations();

    TalonFXMotor motor = buildMotor(logPath, deviceID);
    ArmSignals signals = buildSignals(motor);

    IDynamicMotionMagicRequest positionRequest =
        Phoenix6RequestBuilder.buildDynamicMotionMagicRequest(
            new DynamicMotionMagicVoltage(
                signals.position().getLatestValue().getRotations(),
                maxVelocityAPS.getRotations(),
                maxAccelerationAPSSquared.getRotations()),
            arbitraryFeedForward,
            enableFOC);

    return new DynamicMotionMagicArm(
        logPath,
        motor,
        signals,
        buildVoltageRequest(),
        buildCurrentRequest(),
        positionRequest,
        maxAccelerationAPSSquared,
        maxVelocityAPS,
        config.Slot0.kG);
  }

  public Arm buildMotionMagicArm(
      String logPath,
      Phoenix6DeviceID deviceID,
      Angle2d maxVelocityRPS,
      Angle2d maxAccelerationRPSSquare) {
    config.MotionMagic.MotionMagicCruiseVelocity = maxVelocityRPS.getRotations();
    config.MotionMagic.MotionMagicAcceleration = maxAccelerationRPSSquare.getRotations();

    TalonFXMotor motor = buildMotor(logPath, deviceID);

    ArmSignals signals = buildSignals(motor);

    Phoenix6FeedForwardRequest positionRequest =
        Phoenix6RequestBuilder.buildMotionMagicRequest(
            new MotionMagicVoltage(signals.position().getLatestValue().getRotations()),
            arbitraryFeedForward,
            enableFOC);

    return new Arm(
        logPath,
        motor,
        signals,
        buildVoltageRequest(),
        buildCurrentRequest(),
        positionRequest,
        config.Slot0.kG);
  }

  public Arm buildArm(String logPath, Phoenix6DeviceID deviceID) {
    TalonFXMotor motor = buildMotor(logPath, deviceID);

    ArmSignals signals = buildSignals(motor);

    Phoenix6FeedForwardRequest positionRequest =
        Phoenix6RequestBuilder.buildVelocityPositionRequest(
            new PositionVoltage(signals.position().getLatestValue().getRotations()),
            arbitraryFeedForward,
            enableFOC);

    return new Arm(
        logPath,
        motor,
        signals,
        buildVoltageRequest(),
        buildCurrentRequest(),
        positionRequest,
        config.Slot0.kG);
  }

  public VelocityPositionArm buildVelocityPositionArm(String logPath, Phoenix6DeviceID deviceID) {
    TalonFXMotor motor = buildMotor(logPath, deviceID);

    ArmSignals signals = buildSignals(motor);

    VelocityPositionRequest velocityPositionRequest =
        Phoenix6RequestBuilder.buildVelocityPositionRequest(
            new PositionVoltage(signals.position().getLatestValue().getRotations()),
            arbitraryFeedForward,
            enableFOC);

    return new VelocityPositionArm(
        logPath,
        motor,
        signals,
        buildVoltageRequest(),
        buildCurrentRequest(),
        velocityPositionRequest,
        config.Slot0.kG);
  }

  private TalonFXMotor buildMotor(String logPath, Phoenix6DeviceID deviceID) {
    TalonFXMotor motor =
        new TalonFXMotor(
            logPath,
            deviceID,
            talonFXFollowerConfig,
            sysIdRoutineConfig,
            buildSimulation(
                simulationConstants,
                talonFXFollowerConfig,
                config.Feedback.RotorToSensorRatio * config.Feedback.SensorToMechanismRatio));
    motor.applyConfiguration(config);
    return motor;
  }

  private SingleJointedArmSimulation buildSimulation(
      ArmSimulationConstants simulationConstants,
      TalonFXFollowerConfig followerConfig,
      double gearing) {
    if (simulationConstants == null) {
      return null;
    }
    if (armModel == null) {
      armModel =
          Models.singleJointedArmFromPhysicalConstants(
              gearBox, simulationConstants.momentOfInertiaKgMeterSquared(), gearing);
    }
    return new SingleJointedArmSimulation(
        new SingleJointedArmSim(
            armModel,
            gearBox,
            gearing,
            simulationConstants.armLengthMeters(),
            simulationConstants.minPosition().getRadians(),
            simulationConstants.maxPosition().getRadians(),
            false,
            simulationConstants.startingPosition().getRadians()),
        gearing);
  }

  private Phoenix6Request<Double> buildVoltageRequest() {
    return Phoenix6RequestBuilder.buildVoltageOutRequest(new VoltageOut(0), enableFOC);
  }

  private Phoenix6Request<Double> buildCurrentRequest() {
    return Phoenix6RequestBuilder.buildTorqueCurrentFOCRequest(new TorqueCurrentFOC(0));
  }

  private ArmSignals buildSignals(TalonFXMotor motor) {
    Phoenix6AngleSignal velocity =
        Phoenix6SignalBuilder.buildAngleSignal(
            motor.getDevice().getVelocity(),
            signalsFrequency,
            AngleUnit.ROTATIONS,
            motor.getBusChain());
    return new ArmSignals(
        Phoenix6SignalBuilder.buildDoubleSignal(
            motor.getDevice().getMotorVoltage(), signalsFrequency, motor.getBusChain()),
        Phoenix6SignalBuilder.buildDoubleSignal(
            motor.getDevice().getStatorCurrent(), signalsFrequency, motor.getBusChain()),
        Phoenix6SignalBuilder.buildDoubleSignal(
            motor.getDevice().getTorqueCurrent(), signalsFrequency, motor.getBusChain()),
        velocity,
        Phoenix6SignalBuilder.buildLatencySignalWithoutRegisteringSlope(
            motor.getDevice().getPosition(),
            velocity.getSignal(),
            signalsFrequency,
            AngleUnit.ROTATIONS,
            motor.getBusChain()));
  }
}
