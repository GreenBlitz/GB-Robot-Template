
package frc.robot.subsystems.swerve.factories.modules.steer;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.config.ClosedLoopConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.constants.MathConstants;
import frc.robot.Robot;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.rev.motors.*;
import frc.robot.hardware.rev.request.SparkMaxRequestBuilder;
import frc.robot.hardware.signal.supplied.SuppliedAngleSignal;
import frc.robot.hardware.signal.supplied.SuppliedDoubleSignal;
import frc.robot.hardware.simulations.wpilib.SimpleMotorSimulation;
import frc.robot.subsystems.swerve.module.ModuleUtil;
import frc.robot.subsystems.swerve.module.records.SteerRequests;
import frc.robot.subsystems.swerve.module.records.SteerSignals;
import frc.utils.AngleUnit;

public class SparkMaxSteerBuilder {

	public static final double GEAR_RATIO = 7.13;
	private static final double MOMENT_OF_INERTIA_METERS_SQUARED = 0.001;

	private static SysIdRoutine.Config buildSysidConfig(String logPath) {
		return new SysIdRoutine.Config(
			Units.Volts.of(1).per(Units.Second),
			Units.Volts.of(7),
			null,
			state -> SignalLogger.writeString(logPath + "/state", state.toString())
		);
	}

	private static SimpleMotorSimulation buildMechanismSimulation() {
		return new SimpleMotorSimulation(
			new DCMotorSim(
				LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), MOMENT_OF_INERTIA_METERS_SQUARED, GEAR_RATIO),
				DCMotor.getNEO(1)
			)
		);
	}

	private static SparkMaxConfiguration buildMotorConfig(boolean inverted, ModuleUtil.ModulePosition position) {
		SparkMaxConfiguration steerConfig = new SparkMaxConfiguration();

		steerConfig.getSparkMaxConfig().inverted(inverted);

		steerConfig.getSparkMaxConfig().idleMode(SparkBaseConfig.IdleMode.kCoast);
		steerConfig.getSparkMaxConfig().smartCurrentLimit(30);

		steerConfig.getSparkMaxConfig().encoder.positionConversionFactor(1 / GEAR_RATIO);
		steerConfig.getSparkMaxConfig().encoder.velocityConversionFactor(1 / GEAR_RATIO);

		ClosedLoopConfig closedLoopConfig = new ClosedLoopConfig();
		if (Robot.ROBOT_TYPE.isReal()) {
			switch (position) {
				case BACK_LEFT -> {
					closedLoopConfig.feedForward.kS(0.25);
					closedLoopConfig.feedForward.kV(0);
					closedLoopConfig.feedForward.kA(0);
					closedLoopConfig.p(67);
					closedLoopConfig.i(0);
					closedLoopConfig.d(1);
				}
				case BACK_RIGHT -> {
					closedLoopConfig.feedForward.kS(0.25);
					closedLoopConfig.feedForward.kV(0);
					closedLoopConfig.feedForward.kA(0);
					closedLoopConfig.p(70);
					closedLoopConfig.i(0);
					closedLoopConfig.d(1);
				}
				case FRONT_LEFT -> {
					closedLoopConfig.feedForward.kS(0.2998046875);
					closedLoopConfig.feedForward.kV(0);
					closedLoopConfig.feedForward.kA(0);
					closedLoopConfig.p(70);
					closedLoopConfig.i(0);
					closedLoopConfig.d(1);
				}
				case FRONT_RIGHT -> {
					closedLoopConfig.feedForward.kS(0.349609375);
					closedLoopConfig.feedForward.kV(0);
					closedLoopConfig.feedForward.kA(0);
					closedLoopConfig.p(60);
					closedLoopConfig.i(0);
					closedLoopConfig.d(0);
				}
			}
		} else {
			closedLoopConfig.feedForward.kS(0);
			closedLoopConfig.feedForward.kV(0);
			closedLoopConfig.feedForward.kA(0);
			closedLoopConfig.p(35);
			closedLoopConfig.i(0);
			closedLoopConfig.d(0);
		}
		steerConfig.getSparkMaxConfig().apply(closedLoopConfig);
		steerConfig.getSparkMaxConfig().closedLoop.positionWrappingEnabled(true);

		return steerConfig;
	}

	static ControllableMotor buildSteer(String logPath, SparkMaxDeviceID deviceID, boolean inverted, ModuleUtil.ModulePosition modulePosition) {
		SparkMaxWrapper wrapper = new SparkMaxWrapper(deviceID);
		wrapper.setPosition(MathConstants.ZERO_DEGREES);

		BrushlessSparkMAXMotor motor = new BrushlessSparkMAXMotor(logPath, wrapper, buildMechanismSimulation(), buildSysidConfig(logPath));
		motor.applyConfiguration(buildMotorConfig(inverted, modulePosition));
		return motor;
	}

	static SteerRequests buildRequests() {
		return new SteerRequests(
			SparkMaxRequestBuilder.build(MathConstants.ZERO_DEGREES, SparkBase.ControlType.kPosition, ClosedLoopSlot.kSlot0),
			SparkMaxRequestBuilder.build(0.0, SparkBase.ControlType.kVoltage, ClosedLoopSlot.kSlot0)
		);
	}

	static SteerSignals buildSignals(BrushlessSparkMAXMotor drive) {
		SuppliedDoubleSignal voltageSignal = new SuppliedDoubleSignal(drive.getLogPath() + "/Voltage", drive.getMotor()::getVoltage);
		SuppliedDoubleSignal currentSignal = new SuppliedDoubleSignal(drive.getLogPath() + "/Current", drive.getMotor()::getOutputCurrent);

		SuppliedAngleSignal velocitySignal = new SuppliedAngleSignal(
			drive.getLogPath() + "/Velocity",
			() -> drive.getMotor().getVelocityAPS().getRotations(),
			AngleUnit.ROTATIONS
		);
		SuppliedAngleSignal positionSignal = new SuppliedAngleSignal(
			drive.getLogPath() + "/Position",
			() -> drive.getMotor().getEncoder().getPosition(),
			AngleUnit.ROTATIONS
		);

		return new SteerSignals(positionSignal, velocitySignal, currentSignal, voltageSignal);
	}

}
