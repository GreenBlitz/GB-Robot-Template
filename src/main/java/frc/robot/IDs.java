package frc.robot;

import com.revrobotics.spark.SparkLowLevel;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.rev.motors.SparkMaxDeviceID;

public class IDs {

	public static class TalonFXIDs {

		public static final Phoenix6DeviceID SWERVE_FRONT_LEFT_STEER = new Phoenix6DeviceID(0, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_FRONT_LEFT_DRIVE = new Phoenix6DeviceID(1, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_FRONT_RIGHT_STEER = new Phoenix6DeviceID(2, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_FRONT_RIGHT_DRIVE = new Phoenix6DeviceID(3, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_BACK_LEFT_STEER = new Phoenix6DeviceID(4, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_BACK_LEFT_DRIVE = new Phoenix6DeviceID(5, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_BACK_RIGHT_STEER = new Phoenix6DeviceID(6, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_BACK_RIGHT_DRIVE = new Phoenix6DeviceID(7, BusChain.ROBORIO);

	}

	public static class CANCoderIDs {

		public static final Phoenix6DeviceID SWERVE_FRONT_LEFT = new Phoenix6DeviceID(0, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_FRONT_RIGHT = new Phoenix6DeviceID(1, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_BACK_LEFT = new Phoenix6DeviceID(2, BusChain.ROBORIO);

		public static final Phoenix6DeviceID SWERVE_BACK_RIGHT = new Phoenix6DeviceID(3, BusChain.ROBORIO);

	}

	public static class Pigeon2IDs {

		public static final Phoenix6DeviceID CHASSIS = new Phoenix6DeviceID(0, BusChain.ROBORIO);

	}

	public static class CANdleIDs {
	}

	public static class SparkMAXIDs {

		public static final SparkMaxDeviceID SWERVE_FRONT_LEFT_STEER = new SparkMaxDeviceID(0, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_FRONT_LEFT_DRIVE = new SparkMaxDeviceID(1, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_FRONT_RIGHT_STEER = new SparkMaxDeviceID(2, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_FRONT_RIGHT_DRIVE = new SparkMaxDeviceID(3, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_BACK_LEFT_STEER = new SparkMaxDeviceID(4, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_BACK_LEFT_DRIVE = new SparkMaxDeviceID(5, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_BACK_RIGHT_STEER = new SparkMaxDeviceID(6, SparkLowLevel.MotorType.kBrushless);

		public static final SparkMaxDeviceID SWERVE_BACK_RIGHT_DRIVE = new SparkMaxDeviceID(7, SparkLowLevel.MotorType.kBrushless);

	}

	public static class DigitalInputsIDs {
	}

}
