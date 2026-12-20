package frc.robot.subsystems.roller;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.Phoenix6FeedForwardRequest;
import frc.robot.hardware.phoenix6.request.Phoenix6Request;
import frc.robot.hardware.phoenix6.request.Phoenix6RequestBuilder;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.hardware.simulations.MechanismSimulation;
import frc.robot.hardware.simulations.wpilib.FlywheelSimulation;
import frc.robot.hardware.simulations.wpilib.SimpleMotorSimulation;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.FlywheelSim;

public class TalonFXRollerBuilder {

  private final TalonFXConfiguration config;
  private TalonFXFollowerConfig followerConfig = new TalonFXFollowerConfig();
  private SysIdRoutine.Config sysIdRoutineConfig = new SysIdRoutine.Config();
  private double signalsFrequency = RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
  private double arbitraryFeedForward = 0.0;
  private boolean enableFOC = true;
  private LinearSystem<N1, N1, N1> rollerModel = null;
  private DCMotor gearbox = DCMotor.getKrakenX60(1);
  private RollerSimulationConstants simulationConstants = null;
  private Double simulationGearing;

  public TalonFXRollerBuilder() {
    this.config = new TalonFXConfiguration();
  }

  public TalonFXRollerBuilder withInverted(boolean isInverted) {
    config.MotorOutput.Inverted =
        isInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    return this;
  }

  public TalonFXRollerBuilder withDisableFOC() {
    enableFOC = false;
    return this;
  }

  public TalonFXRollerBuilder withSupplyCurrentLimit(double currentLimit) {
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = currentLimit;
    return this;
  }

  public TalonFXRollerBuilder withStatorCurrentLimit(double currentLimit) {
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = currentLimit;
    return this;
  }

  public TalonFXRollerBuilder withFeedbackConfigs(FeedbackConfigs feedbackConfigs) {
    config.Feedback = feedbackConfigs;
    return this;
  }

  public TalonFXRollerBuilder withTalonFXFollowerConfig(TalonFXFollowerConfig followerConfig) {
    this.followerConfig = followerConfig;
    this.gearbox = DCMotor.getKrakenX60(followerConfig.followerIDs.length + 1);
    updatePhysicalSimulationModel();
    return this;
  }

  public TalonFXRollerBuilder withSysIdRoutineConfig(SysIdRoutine.Config sysIdRoutineConfig) {
    this.sysIdRoutineConfig = sysIdRoutineConfig;
    return this;
  }

  public TalonFXRollerBuilder withSignalsFrequency(double signalsFrequency) {
    this.signalsFrequency = signalsFrequency;
    return this;
  }

  public TalonFXRollerBuilder withArbitraryFeedForward(double arbitraryFeedForward) {
    this.arbitraryFeedForward = arbitraryFeedForward;
    return this;
  }

  public TalonFXRollerBuilder withSimulationConstants(
      RollerSimulationConstants simulationConstants) {
    this.simulationConstants = simulationConstants;
    updatePhysicalSimulationModel();
    return this;
  }

  public TalonFXRollerBuilder withSimulationFromPhysicalConstants(double gearing) {
    this.simulationGearing = gearing;
    updatePhysicalSimulationModel();
    return this;
  }

  private void updatePhysicalSimulationModel() {
    if (simulationConstants != null && simulationGearing != null) {
      rollerModel =
          Models.flywheelFromPhysicalConstants(
              gearbox, simulationConstants.momentOfInertiaKgMeterSquared(), simulationGearing);
    }
  }

  public Roller buildRoller(String logPath, Phoenix6DeviceID deviceID) {
    TalonFXMotor motor = buildMotor(logPath, deviceID);
    return new Roller(logPath, motor, buildSignals(motor), buildVoltageRequest());
  }

  public VelocityRoller buildVelocityRoller(
      String logPath,
      Phoenix6DeviceID deviceID,
      Slot0Configs realSlotsConfig,
      Slot0Configs simulationSlotsConfig) {
    config.Slot0 = Robot.ROBOT_TYPE.isSimulation() ? simulationSlotsConfig : realSlotsConfig;

    TalonFXMotor motor = buildMotor(logPath, deviceID);
    RollerSignals signals = buildSignals(motor);

    Phoenix6FeedForwardRequest velocityRequest =
        Phoenix6RequestBuilder.buildVelocityVoltageRequest(
            new VelocityVoltage(0), arbitraryFeedForward, enableFOC);

    return new VelocityRoller(logPath, motor, signals, buildVoltageRequest(), velocityRequest);
  }

  public VelocityRoller buildBangBangVelocityRoller(
      String logPath, Phoenix6DeviceID deviceID, double maxForwardPower, double maxBackwardPower) {
    TalonFXMotor motor = buildMotor(logPath, deviceID);
    RollerSignals signals = buildSignals(motor);

    Phoenix6Request<Angle2d> velocityRequest =
        Phoenix6RequestBuilder.buildBangBangRequest(
            signals.velocity()::getLatestValue, maxForwardPower, maxBackwardPower, enableFOC);

    return new VelocityRoller(logPath, motor, signals, buildVoltageRequest(), velocityRequest);
  }

  private TalonFXMotor buildMotor(String logPath, Phoenix6DeviceID deviceID) {
    TalonFXMotor motor =
        new TalonFXMotor(logPath, deviceID, followerConfig, sysIdRoutineConfig, buildSimulation());
    motor.applyConfiguration(config);
    return motor;
  }

  private MechanismSimulation buildSimulation() {
    if (simulationConstants == null) {
      return null;
    }

    double gearing =
        simulationGearing == null
            ? config.Feedback.SensorToMechanismRatio * config.Feedback.RotorToSensorRatio
            : simulationGearing;
    double momentOfInertia = simulationConstants.momentOfInertiaKgMeterSquared();
    if (rollerModel == null) {
      rollerModel = Models.flywheelFromPhysicalConstants(gearbox, momentOfInertia, gearing);
    }
    return switch (simulationConstants.rollerType()) {
      case FLYWHEEL -> new FlywheelSimulation(new FlywheelSim(rollerModel, gearbox));
      case SIMPLE ->
          new SimpleMotorSimulation(
              new DCMotorSim(
                  Models.singleJointedArmFromPhysicalConstants(gearbox, momentOfInertia, gearing),
                  gearbox));
    };
  }

  private Phoenix6Request<Double> buildVoltageRequest() {
    return Phoenix6RequestBuilder.buildVoltageOutRequest(new VoltageOut(0), enableFOC);
  }

  private RollerSignals buildSignals(TalonFXMotor motor) {
    Phoenix6AngleSignal velocitySignal =
        Phoenix6SignalBuilder.buildAngleSignal(
            motor.getDevice().getVelocity(),
            signalsFrequency,
            AngleUnit.ROTATIONS,
            motor.getBusChain());

    return new RollerSignals(
        Phoenix6SignalBuilder.buildDoubleSignal(
            motor.getDevice().getMotorVoltage(), signalsFrequency, motor.getBusChain()),
        Phoenix6SignalBuilder.buildDoubleSignal(
            motor.getDevice().getStatorCurrent(), signalsFrequency, motor.getBusChain()),
        velocitySignal,
        Phoenix6SignalBuilder.buildLatencySignalWithoutRegisteringSlope(
            motor.getDevice().getPosition(),
            velocitySignal.getSignal(),
            signalsFrequency,
            AngleUnit.ROTATIONS,
            motor.getBusChain()));
  }
}
