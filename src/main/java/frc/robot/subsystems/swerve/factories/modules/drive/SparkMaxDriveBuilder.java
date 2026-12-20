
package frc.robot.subsystems.swerve.factories.modules.drive;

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
import frc.robot.subsystems.swerve.module.records.DriveRequests;
import frc.robot.subsystems.swerve.module.records.DriveSignals;
import frc.utils.AngleUnit;

public class SparkMaxDriveBuilder {

	public static final int SLIP_CURRENT = 60;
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

	private static SparkMaxConfiguration buildMotorConfig(boolean inverted) {
		SparkMaxConfiguration driveConfig = new SparkMaxConfiguration();

		driveConfig.getSparkMaxConfig().inverted(inverted);

		driveConfig.getSparkMaxConfig().idleMode(SparkBaseConfig.IdleMode.kBrake);
		driveConfig.getSparkMaxConfig().encoder.positionConversionFactor(1 / GEAR_RATIO);
		driveConfig.getSparkMaxConfig().encoder.velocityConversionFactor(1 / (GEAR_RATIO));

		driveConfig.getSparkMaxConfig().smartCurrentLimit(SLIP_CURRENT);

		ClosedLoopConfig closedLoopConfig = new ClosedLoopConfig();
		if (Robot.ROBOT_TYPE.isReal()) {
			// Velocity Voltage
			closedLoopConfig.feedForward.kS(0.15916);
			closedLoopConfig.feedForward.kV(0.90548);
			closedLoopConfig.feedForward.kA(0.079923);

			closedLoopConfig.p(3);
			closedLoopConfig.i(0);
			closedLoopConfig.d(0);
		} else {
			// Velocity Voltage
			closedLoopConfig.feedForward.kS(0);
			closedLoopConfig.feedForward.kV(0);
			closedLoopConfig.feedForward.kA(0);

			closedLoopConfig.p(10);
			closedLoopConfig.i(0);
			closedLoopConfig.d(0);
		}
		driveConfig.getSparkMaxConfig().apply(closedLoopConfig);

		return driveConfig;
	}

	static ControllableMotor buildDrive(String logPath, SparkMaxDeviceID deviceID, boolean inverted) {
		SparkMaxWrapper wrapper = new SparkMaxWrapper(deviceID);
		wrapper.setPosition(MathConstants.ZERO_DEGREES);

		BrushlessSparkMAXMotor motor = new BrushlessSparkMAXMotor(logPath, wrapper, buildMechanismSimulation(), buildSysidConfig(logPath));
		motor.applyConfiguration(buildMotorConfig(inverted));
		return motor;
	}

	static DriveRequests buildRequests() {
		return new DriveRequests(
			SparkMaxRequestBuilder.build(MathConstants.ZERO_DEGREES, SparkBase.ControlType.kVelocity, ClosedLoopSlot.kSlot0),
			SparkMaxRequestBuilder.build(0.0, SparkBase.ControlType.kVoltage, ClosedLoopSlot.kSlot0),
			SparkMaxRequestBuilder.build(0.0, SparkBase.ControlType.kCurrent, ClosedLoopSlot.kSlot0)
		);
	}

	static DriveSignals buildSignals(BrushlessSparkMAXMotor drive) {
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

		return new DriveSignals(positionSignal, velocitySignal, currentSignal, voltageSignal);
	}

}
