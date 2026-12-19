package frc.robot.subsystems.swerve.factories.modules.drive;

import frc.robot.IDs;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.rev.motors.BrushlessSparkMAXMotor;
import frc.robot.subsystems.swerve.module.ModuleConstants;
import frc.robot.subsystems.swerve.module.ModuleUtil;
import frc.robot.subsystems.swerve.module.records.DriveRequests;
import frc.robot.subsystems.swerve.module.records.DriveSignals;
import frc.utils.MotorType;

public class DriveFactory {

	public static MotorType MOTOR_TYPE = MotorType.TALON_FX;

	public static ControllableMotor createDrive(String logPath, ModuleUtil.ModulePosition modulePosition) {
		logPath += ModuleConstants.MODULES_LOG_PATH_ADDITION + "/" + modulePosition + "/Drive";
		return switch (MOTOR_TYPE) {
			case TALON_FX -> switch (modulePosition) {
				case FRONT_LEFT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_FRONT_LEFT_DRIVE, true);
				case FRONT_RIGHT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_FRONT_RIGHT_DRIVE, true);
				case BACK_LEFT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_BACK_LEFT_DRIVE, true);
				case BACK_RIGHT -> KrakenX60DriveBuilder.buildDrive(logPath, IDs.TalonFXIDs.SWERVE_BACK_RIGHT_DRIVE, true);
			};
			case SPARK_MAX -> switch (modulePosition) {
				case FRONT_LEFT -> SparkMaxDriveBuilder.buildDrive(logPath, IDs.SparkMAXIDs.SWERVE_FRONT_LEFT_DRIVE, true);
				case FRONT_RIGHT -> SparkMaxDriveBuilder.buildDrive(logPath, IDs.SparkMAXIDs.SWERVE_FRONT_RIGHT_DRIVE, true);
				case BACK_LEFT -> SparkMaxDriveBuilder.buildDrive(logPath, IDs.SparkMAXIDs.SWERVE_BACK_LEFT_DRIVE, true);
				case BACK_RIGHT -> SparkMaxDriveBuilder.buildDrive(logPath, IDs.SparkMAXIDs.SWERVE_BACK_RIGHT_DRIVE, true);
			};
		};
	}

	public static DriveRequests createRequests() {
		return switch (MOTOR_TYPE) {
			case TALON_FX -> KrakenX60DriveBuilder.buildRequests();
			case SPARK_MAX -> SparkMaxDriveBuilder.buildRequests();
		};
	}

	public static DriveSignals createSignals(ControllableMotor drive) {
		return switch (MOTOR_TYPE) {
			case TALON_FX -> KrakenX60DriveBuilder.buildSignals((TalonFXMotor) drive);
			case SPARK_MAX -> SparkMaxDriveBuilder.buildSignals((BrushlessSparkMAXMotor) drive);
		};
	}

}
