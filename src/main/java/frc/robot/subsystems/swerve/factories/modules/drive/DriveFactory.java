package frc.robot.subsystems.swerve.factories.modules.drive;

import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.Robot;
import frc.robot.IDs;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.subsystems.swerve.module.ModuleConstants;
import frc.robot.subsystems.swerve.module.ModuleUtil;
import frc.robot.subsystems.swerve.module.records.DriveRequests;
import frc.robot.subsystems.swerve.module.records.DriveSignals;

public class DriveFactory {

	public static ControllableMotor createDrive(String logPath, ModuleUtil.ModulePosition modulePosition) {
		logPath += ModuleConstants.MODULES_LOG_PATH_ADDITION + "/" + modulePosition + "/Drive";
		return switch (modulePosition) {
			case FRONT_LEFT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_FRONT_LEFT_DRIVE, true);
			case FRONT_RIGHT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_FRONT_RIGHT_DRIVE, true);
			case BACK_LEFT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_BACK_LEFT_DRIVE, true);
			case BACK_RIGHT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_BACK_RIGHT_DRIVE, true);
		};
	}

	public static DriveRequests createRequests() {
		return KrakenX60DriveBuilder.buildRequests();
	}

	public static DriveSignals createSignals(ControllableMotor drive) {
		TalonFXMotor motor = (TalonFXMotor) drive;
		return switch (Robot.ROBOT_TYPE) {
			case REAL ->
				motor.getBusChain() == BusChain.CHASSIS
					? KrakenX60DriveBuilder.buildThreadedSignals(motor)
					: KrakenX60DriveBuilder.buildSignals(motor);
			case REPLAY -> KrakenX60DriveBuilder.buildThreadedSignals(motor);
			case SIMULATION -> KrakenX60DriveBuilder.buildSignals(motor);
		};
	}

}
