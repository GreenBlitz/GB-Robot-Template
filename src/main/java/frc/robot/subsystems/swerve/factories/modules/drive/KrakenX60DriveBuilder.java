
package frc.robot.subsystems.swerve.factories.modules.drive;

import frc.robot.hardware.phoenix6.signal.threaded.ThreadedLatencySignal;
import frc.robot.hardware.phoenix6.signal.threaded.ThreadedAngleSignal;
import frc.robot.hardware.phoenix6.signal.threaded.Phoenix6ThreadSignalBuilder;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.simulations.wpilib.SimpleMotorSimulation;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.phoenix6.request.Phoenix6RequestBuilder;
import frc.robot.hardware.phoenix6.signal.Phoenix6AngleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6DoubleSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6LatencySignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.subsystems.swerve.module.records.DriveRequests;
import frc.robot.subsystems.swerve.module.records.DriveSignals;
import frc.utils.AngleUnit;

public class KrakenX60DriveBuilder {

	public static final double SLIP_CURRENT = 60;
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
				LinearSystemId.createDCMotorSystem(DCMotor.getKrakenX60Foc(1), MOMENT_OF_INERTIA_METERS_SQUARED, GEAR_RATIO),
				DCMotor.getKrakenX60Foc(1)
			)
		);
	}

	private static TalonFXConfiguration buildMotorConfig(boolean inverted) {
		TalonFXConfiguration driveConfig = new TalonFXConfiguration();

		driveConfig.MotorOutput.Inverted = inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;

		driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
		driveConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO;

		driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = SLIP_CURRENT;
		driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -SLIP_CURRENT;
		driveConfig.CurrentLimits.StatorCurrentLimit = SLIP_CURRENT;
		driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;

		if (Robot.ROBOT_TYPE.isReal()) {
			// Velocity Voltage
			driveConfig.Slot0.kS = 0.15916;
			driveConfig.Slot0.kV = 0.90548;
			driveConfig.Slot0.kA = 0.079923;
			driveConfig.Slot0.kP = 3;
			driveConfig.Slot0.kI = 0;
			driveConfig.Slot0.kD = 0;

			// Velocity Torque
			driveConfig.Slot1.kS = 5.1;
			driveConfig.Slot1.kV = 0;
			driveConfig.Slot1.kA = GEAR_RATIO / (1 / DCMotor.getKrakenX60Foc(1).KtNMPerAmp);
			driveConfig.Slot1.kP = 40;
			driveConfig.Slot1.kI = 0;
			driveConfig.Slot1.kD = 0;
		} else {
			// Velocity Voltage
			driveConfig.Slot0.kS = 0;
			driveConfig.Slot0.kV = 0;
			driveConfig.Slot0.kA = 0;
			driveConfig.Slot0.kP = 10;
			driveConfig.Slot0.kI = 0;
			driveConfig.Slot0.kD = 0;

			// Velocity Torque
			driveConfig.Slot1.kS = 5.1;
			driveConfig.Slot1.kV = 0;
			driveConfig.Slot1.kA = GEAR_RATIO / (1 / DCMotor.getKrakenX60Foc(1).KtNMPerAmp);
			driveConfig.Slot1.kP = 40;
			driveConfig.Slot1.kI = 0;
			driveConfig.Slot1.kD = 0;
		}

		return driveConfig;
	}

	static ControllableMotor buildDrive(String logPath, Phoenix6DeviceID deviceID, boolean inverted) {
		TalonFXMotor drive = new TalonFXMotor(logPath, deviceID, buildSysidConfig(logPath), buildMechanismSimulation());
		drive.applyConfiguration(buildMotorConfig(inverted));
		return drive;
	}

	static DriveRequests buildRequests() {
		return new DriveRequests(
			Phoenix6RequestBuilder.buildVelocityTorqueCurrentFOCRequest(new VelocityTorqueCurrentFOC(0).withSlot(1), 0),
			Phoenix6RequestBuilder.buildVoltageOutRequest(new VoltageOut(0), true),
			Phoenix6RequestBuilder.buildTorqueCurrentFOCRequest(new TorqueCurrentFOC(0))
		);
	}

	static DriveSignals buildSignals(TalonFXMotor drive) {
		Phoenix6DoubleSignal voltageSignal = Phoenix6SignalBuilder
			.buildDoubleSignal(drive.getDevice().getMotorVoltage(), RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ, drive.getBusChain());
		Phoenix6DoubleSignal currentSignal = Phoenix6SignalBuilder
			.buildDoubleSignal(drive.getDevice().getTorqueCurrent(), RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ, drive.getBusChain());
		Phoenix6AngleSignal velocitySignal = Phoenix6SignalBuilder.buildAngleSignal(
			drive.getDevice().getVelocity(),
			RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ,
			AngleUnit.ROTATIONS,
			drive.getBusChain()
		);
		Phoenix6LatencySignal positionSignal = Phoenix6SignalBuilder.buildLatencySignalWithoutRegisteringSlope(
			drive.getDevice().getPosition(),
			velocitySignal.getSignal(),
			RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ,
			AngleUnit.ROTATIONS,
			drive.getBusChain()
		);

		return new DriveSignals(positionSignal, velocitySignal, currentSignal, voltageSignal);
	}

	static DriveSignals buildThreadedSignals(TalonFXMotor drive) {
		double frequencyHertz = drive.getBusChain().getOdometryFrequencyHertz();
		ThreadedAngleSignal velocitySignal = Phoenix6ThreadSignalBuilder
			.build(drive.getDevice().getVelocity(), frequencyHertz, AngleUnit.ROTATIONS, drive.getBusChain());
		ThreadedLatencySignal positionSignal = Phoenix6ThreadSignalBuilder
			.build(drive.getDevice().getPosition(), velocitySignal, frequencyHertz, AngleUnit.ROTATIONS, drive.getBusChain());
		Phoenix6DoubleSignal voltageSignal = Phoenix6SignalBuilder
			.buildDoubleSignal(drive.getDevice().getMotorVoltage(), RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ, drive.getBusChain());
		Phoenix6DoubleSignal currentSignal = Phoenix6SignalBuilder
			.buildDoubleSignal(drive.getDevice().getTorqueCurrent(), RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ, drive.getBusChain());
		return new DriveSignals(positionSignal, velocitySignal, currentSignal, voltageSignal);
	}

}
