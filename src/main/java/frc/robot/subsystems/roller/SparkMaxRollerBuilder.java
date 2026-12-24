package frc.robot.subsystems.roller;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import frc.robot.Robot;
import frc.robot.hardware.digitalinput.IDigitalInput;
import frc.robot.hardware.digitalinput.chooser.ChooserDigitalInput;
import frc.robot.hardware.digitalinput.supplied.SuppliedDigitalInput;
import frc.robot.hardware.rev.motors.BrushlessSparkMAXMotor;
import frc.robot.hardware.rev.motors.SparkMaxConfiguration;
import frc.robot.hardware.rev.motors.SparkMaxDeviceID;
import frc.robot.hardware.rev.motors.SparkMaxWrapper;
import frc.robot.hardware.rev.request.SparkMaxRequest;
import frc.robot.hardware.rev.request.SparkMaxRequestBuilder;
import frc.robot.hardware.signal.supplied.SuppliedAngleSignal;
import frc.robot.hardware.signal.supplied.SuppliedDoubleSignal;
import frc.robot.hardware.simulations.wpilib.FlywheelSimulation;
import frc.utils.AngleUnit;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.util.Pair;

public class SparkMaxRollerBuilder {

	private boolean inverted;
	private double gearRatio;
	private int currentLimit;
	private RollerSimulationConstants simulationConstants;
	private LinearSystem<N1, N1, N1> rollerModel = null;
	private DCMotor gearbox = DCMotor.getNEO(1);
	private SysIdRoutine.Config sysIdRoutineConfig = new SysIdRoutine.Config();

	public SparkMaxRollerBuilder withInverted(boolean inverted) {
		this.inverted = inverted;
		return this;
	}

	public SparkMaxRollerBuilder withGearRatio(double gearRatio) {
		this.gearRatio = gearRatio;
		return this;
	}

	public SparkMaxRollerBuilder withCurrentLimit(int currentLimit) {
		this.currentLimit = currentLimit;
		return this;
	}

	public SparkMaxRollerBuilder withSimulationConstants(RollerSimulationConstants simulationConstants) {
		this.simulationConstants = simulationConstants;
		return this;
	}

	public SparkMaxRollerBuilder withSimulationFromPhysicalConstants(double gearRatio, double momentOfInertiaKgMeterSquared) {
		rollerModel = Models.flywheelFromPhysicalConstants(gearbox, momentOfInertiaKgMeterSquared, gearRatio);
		return this;
	}

	public SparkMaxRollerBuilder withSimulationFromSysIdConstants(double kV, double kA) {
		rollerModel = Models.flywheelFromSysId(kV, kA);
		return this;
	}

	public SparkMaxRollerBuilder withSysIdRoutineConfig(SysIdRoutine.Config sysIdRoutineConfig) {
		this.sysIdRoutineConfig = sysIdRoutineConfig;
		return this;
	}

	public Roller buildRoller(String logPath, SparkMaxDeviceID id) {
		return createRoller(logPath, new SparkMaxWrapper(id));
	}

	public Pair<Roller, IDigitalInput> buildRollerWithDigitalInput(
		String logPath,
		SparkMaxDeviceID id,
		String digitalInputName,
		double debounceTime,
		boolean isForwardLimitSwitch,
		boolean isLimitSwitchInverted
	) {
		SparkMaxWrapper sparkMaxWrapper = new SparkMaxWrapper(id);
		IDigitalInput digitalInput = buildDigitalInput(
			sparkMaxWrapper,
			digitalInputName,
			debounceTime,
			isForwardLimitSwitch,
			isLimitSwitchInverted
		);
		return new Pair<>(createRoller(logPath, sparkMaxWrapper), digitalInput);
	}

	private Roller createRoller(String logPath, SparkMaxWrapper sparkMaxWrapper) {
		BrushlessSparkMAXMotor motor = new BrushlessSparkMAXMotor(
			logPath,
			sparkMaxWrapper,
			buildSimulation(simulationConstants, gearRatio),
			sysIdRoutineConfig
		);
		motor.applyConfiguration(buildConfiguration());

		SuppliedDoubleSignal voltageSignal = new SuppliedDoubleSignal("voltage", sparkMaxWrapper::getVoltage);
		SuppliedDoubleSignal currentSignal = new SuppliedDoubleSignal("current", () -> sparkMaxWrapper.getOutputCurrent().get());
		SuppliedAngleSignal positionSignal = new SuppliedAngleSignal(
			"position",
			() -> sparkMaxWrapper.getEncoder().getPosition().get(),
			AngleUnit.ROTATIONS
		);
		SuppliedAngleSignal velocitySignal = new SuppliedAngleSignal(
			"velocity",
			() -> sparkMaxWrapper.getEncoder().getVelocity().get(),
			AngleUnit.ROTATIONS
		);
		RollerSignals signals = new RollerSignals(voltageSignal, currentSignal, velocitySignal, positionSignal);

		SparkMaxRequest<Double> voltageRequest = SparkMaxRequestBuilder.build(0.0, SparkBase.ControlType.kVoltage, ClosedLoopSlot.kSlot0);
		return new Roller(logPath, motor, signals, voltageRequest);
	}

	private IDigitalInput buildDigitalInput(
		SparkMaxWrapper sparkMaxWrapper,
		String digitalInputName,
		double debounceTime,
		boolean isForwardLimitSwitch,
		boolean isLimitSwitchInverted
	) {
		if (Robot.ROBOT_TYPE.isSimulation()) {
			return new ChooserDigitalInput(digitalInputName);
		}

		if (isForwardLimitSwitch) {
			return new SuppliedDigitalInput(
				() -> sparkMaxWrapper.getForwardLimitSwitch().isPressed().get(),
				new Debouncer(debounceTime),
				isLimitSwitchInverted
			);
		}
		return new SuppliedDigitalInput(
			() -> sparkMaxWrapper.getReverseLimitSwitch().isPressed().get(),
			new Debouncer(debounceTime),
			isLimitSwitchInverted
		);
	}

	private FlywheelSimulation buildSimulation(RollerSimulationConstants simulationConstants, double gearRatio) {
		if (simulationConstants == null) {
			return null;
		}
		double momentOfInertia = simulationConstants.momentOfInertiaKgMeterSquared();
		if (rollerModel == null) {
			rollerModel = Models.flywheelFromPhysicalConstants(gearbox, momentOfInertia, gearRatio);
		}
		return new FlywheelSimulation(new FlywheelSim(rollerModel, gearbox));
	}

	private SparkMaxConfiguration buildConfiguration() {
		SparkMaxConfiguration configs = new SparkMaxConfiguration();
		configs.getSparkMaxConfig().smartCurrentLimit(currentLimit);
		configs.getSparkMaxConfig().inverted(inverted);
		configs.getSparkMaxConfig().encoder.positionConversionFactor(1 / gearRatio);
		configs.getSparkMaxConfig().encoder.velocityConversionFactor(1 / gearRatio);
		return configs;
	}

}
