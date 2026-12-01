package frc.robot.subsystems.mechanism;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.system.plant.DCMotor;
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
import frc.robot.hardware.simulations.MechanismSimulation;
import frc.robot.subsystems.mechanism.builds.RollerBuilds;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerSignals;
import frc.utils.AngleUnit;

/**
 * Staged builder for SparkMax mechanisms. Reach it through {@link MechanismBuilder#withController(SparkMaxDeviceID)}.
 *
 * The SparkMax code only supports rollers today, so there is a single stage with roller builds. Arms and closed-loop builds don't exist on it,
 * so asking for one is a compile error. When SparkMax closed-loop support is added, it becomes a second stage the same way TalonFX gains do.
 */
public final class SparkMAXMechanismBuilder {

	// ---- Stage ----

	public interface BuilderStage extends CommonMechanismSettings<BuilderStage>, RollerBuilds {

		Pair<Roller, IDigitalInput> buildRollerWithDigitalInput(
			String logPath,
			String digitalInputName,
			double debounceTime,
			boolean isForwardLimitSwitch,
			boolean isLimitSwitchInverted
		);

	}


	// ---- State and view ----

	private final MechanismState state = new MechanismState();
	private final SparkMaxDeviceID deviceID;
	private final BuilderView view = new BuilderView();

	private SparkMAXMechanismBuilder(SparkMaxDeviceID deviceID) {
		this.deviceID = deviceID;
	}

	static BuilderStage start(SparkMaxDeviceID deviceID) {
		return new SparkMAXMechanismBuilder(deviceID).view;
	}

	private final class BuilderView extends CommonSettingsView<BuilderStage> implements BuilderStage {

		BuilderView() {
			super(SparkMAXMechanismBuilder.this.state);
		}

		@Override
		public Roller buildRoller(String logPath) {
			return createRoller(logPath, new SparkMaxWrapper(deviceID));
		}

		@Override
		public Pair<Roller, IDigitalInput> buildRollerWithDigitalInput(
			String logPath,
			String digitalInputName,
			double debounceTime,
			boolean isForwardLimitSwitch,
			boolean isLimitSwitchInverted
		) {
			SparkMaxWrapper sparkMaxWrapper = new SparkMaxWrapper(deviceID);

			IDigitalInput digitalInput = buildDigitalInput(
				sparkMaxWrapper,
				digitalInputName,
				debounceTime,
				isForwardLimitSwitch,
				isLimitSwitchInverted
			);
			return new Pair<>(createRoller(logPath, sparkMaxWrapper), digitalInput);
		}

	}


	// ---- Internals ----

	private Roller createRoller(String logPath, SparkMaxWrapper sparkMaxWrapper) {
		MechanismSimulation simulation = state.buildRollerSimulation(DCMotor.getNEO(1), state.gearRatio);

		BrushlessSparkMAXMotor motor = new BrushlessSparkMAXMotor(logPath, sparkMaxWrapper, simulation, state.sysIdRoutineConfig);
		motor.applyConfiguration(createConfiguration());

		SuppliedDoubleSignal voltageSignal = new SuppliedDoubleSignal("voltage", sparkMaxWrapper::getVoltage);
		SuppliedDoubleSignal currentSignal = new SuppliedDoubleSignal("current", sparkMaxWrapper::getOutputCurrent);
		SuppliedAngleSignal positionSignal = new SuppliedAngleSignal(
			"position",
			() -> sparkMaxWrapper.getEncoder().getPosition(),
			AngleUnit.ROTATIONS
		);
		SuppliedAngleSignal velocitySignal = new SuppliedAngleSignal(
			"velocity",
			() -> sparkMaxWrapper.getEncoder().getVelocity(),
			AngleUnit.ROTATIONS
		);

		SparkMaxRequest<Double> voltageRequest = SparkMaxRequestBuilder.build(0.0, SparkBase.ControlType.kVoltage, ClosedLoopSlot.kSlot0);

		return new Roller(logPath, motor, new RollerSignals(voltageSignal, currentSignal, velocitySignal, positionSignal), voltageRequest);
	}

	private IDigitalInput buildDigitalInput(
		SparkMaxWrapper sparkMaxWrapper,
		String name,
		double debounceTime,
		boolean isForwardLimitSwitch,
		boolean isLimitSwitchInverted
	) {
		if (Robot.ROBOT_TYPE.isSimulation()) {
			return new ChooserDigitalInput(name);
		}
		return new SuppliedDigitalInput(
			() -> isForwardLimitSwitch
				? sparkMaxWrapper.getForwardLimitSwitch().isPressed()
				: sparkMaxWrapper.getReverseLimitSwitch().isPressed(),
			new Debouncer(debounceTime),
			isLimitSwitchInverted
		);
	}

	/** A fresh configuration every time, built from the current settings. */
	private SparkMaxConfiguration createConfiguration() {
		SparkMaxConfiguration configs = new SparkMaxConfiguration();
		configs.getSparkMaxConfig().inverted(state.inverted);
		configs.getSparkMaxConfig().encoder.positionConversionFactor(1 / state.gearRatio);
		configs.getSparkMaxConfig().encoder.velocityConversionFactor(1 / state.gearRatio);
		if (state.currentLimit != null) {
			configs.getSparkMaxConfig().smartCurrentLimit((int) Math.round(state.currentLimit));
		}
		if (state.brake) {
			configs.getSparkMaxConfig().idleMode(IdleMode.kBrake);
		}
		return configs;
	}

}
