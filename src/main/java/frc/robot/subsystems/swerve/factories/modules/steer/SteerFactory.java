package frc.robot.subsystems.swerve.factories.modules.steer;

import frc.robot.IDs;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.rev.motors.BrushlessSparkMAXMotor;
import frc.robot.subsystems.swerve.module.ModuleConstants;
import frc.robot.subsystems.swerve.module.ModuleUtil;
import frc.robot.subsystems.swerve.module.records.SteerRequests;
import frc.robot.subsystems.swerve.module.records.SteerSignals;
import frc.utils.MotorType;

public class SteerFactory {

	public static MotorType MOTOR_TYPE = MotorType.TALON_FX;

	public static ControllableMotor createSteer(String logPath, ModuleUtil.ModulePosition modulePosition) {
		logPath += ModuleConstants.MODULES_LOG_PATH_ADDITION + "/" + modulePosition + "/Steer";
		return switch (MOTOR_TYPE) {
			case TALON_FX -> switch (modulePosition) {
				case FRONT_LEFT ->
					KrakenX60SteerBuilder
						.buildSteer(logPath, IDs.TalonFXIDs.SWERVE_FRONT_LEFT_STEER, IDs.CANCoderIDs.SWERVE_FRONT_LEFT, false, modulePosition);
				case FRONT_RIGHT ->
					KrakenX60SteerBuilder
						.buildSteer(logPath, IDs.TalonFXIDs.SWERVE_FRONT_RIGHT_STEER, IDs.CANCoderIDs.SWERVE_FRONT_RIGHT, false, modulePosition);
				case BACK_LEFT ->
					KrakenX60SteerBuilder
						.buildSteer(logPath, IDs.TalonFXIDs.SWERVE_BACK_LEFT_STEER, IDs.CANCoderIDs.SWERVE_BACK_LEFT, false, modulePosition);
				case BACK_RIGHT ->
					KrakenX60SteerBuilder
						.buildSteer(logPath, IDs.TalonFXIDs.SWERVE_BACK_RIGHT_STEER, IDs.CANCoderIDs.SWERVE_BACK_RIGHT, false, modulePosition);
			};
			case SPARK_MAX -> switch (modulePosition) {
				case FRONT_LEFT -> SparkMaxSteerBuilder.buildSteer(logPath, IDs.SparkMAXIDs.SWERVE_FRONT_LEFT_STEER, false, modulePosition);
				case FRONT_RIGHT -> SparkMaxSteerBuilder.buildSteer(logPath, IDs.SparkMAXIDs.SWERVE_FRONT_RIGHT_STEER, false, modulePosition);
				case BACK_LEFT -> SparkMaxSteerBuilder.buildSteer(logPath, IDs.SparkMAXIDs.SWERVE_BACK_LEFT_STEER, false, modulePosition);
				case BACK_RIGHT -> SparkMaxSteerBuilder.buildSteer(logPath, IDs.SparkMAXIDs.SWERVE_BACK_RIGHT_STEER, false, modulePosition);
			};
		};
	}

	public static SteerRequests createRequests() {
		return switch (MOTOR_TYPE) {
			case TALON_FX -> KrakenX60SteerBuilder.buildRequests();
			case SPARK_MAX -> SparkMaxSteerBuilder.buildRequests();
		};
	}

	public static SteerSignals createSignals(ControllableMotor steer) {
		return switch (MOTOR_TYPE) {
			case TALON_FX -> KrakenX60SteerBuilder.buildSignals((TalonFXMotor) steer);
			case SPARK_MAX -> SparkMaxSteerBuilder.buildSignals((BrushlessSparkMAXMotor) steer);
		};
	}

}
