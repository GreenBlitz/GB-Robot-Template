package frc.robot.imu.factories;

import frc.robot.hardware.phoenix6.signal.threaded.ThreadedAngleSignal;
import frc.robot.hardware.phoenix6.signal.threaded.Phoenix6ThreadSignalBuilder;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import frc.robot.hardware.interfaces.IIMU;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.imu.Pigeon2IMU;
import frc.robot.hardware.phoenix6.imu.Pigeon2Wrapper;
import frc.robot.hardware.signal.AngleSignal;
import frc.robot.hardware.signal.DoubleSignal;
import frc.robot.imu.IMUSignals;
import frc.utils.AngleUnit;
import frc.utils.alerts.Alert;

public class Pigeon2IMUBuilder {

	private static final int APPLY_CONFIG_RETRIES = 5;

	private static Pigeon2Configuration buildIMUConfig() {
		Pigeon2Configuration imuConfig = new Pigeon2Configuration();
		imuConfig.MountPose.MountPoseYaw = -91.42034149169922;
		imuConfig.MountPose.MountPosePitch = 0.3520643711090088;
		imuConfig.MountPose.MountPoseRoll = -1.9781156778335571;
		return imuConfig;
	}

	static IIMU buildIMU(String logPath, Phoenix6DeviceID id) {
		Pigeon2Wrapper pigeon2Wrapper = new Pigeon2Wrapper(id);
		Pigeon2Configuration pigeon2Configuration = buildIMUConfig();

		if (!pigeon2Wrapper.applyConfiguration(pigeon2Configuration, APPLY_CONFIG_RETRIES).isOK()) {
			new Alert(Alert.AlertType.ERROR, logPath + "ConfigurationFailAt", true).report();
		}

		return new Pigeon2IMU(logPath, pigeon2Wrapper);
	}

	private static ThreadedAngleSignal buildAuxiliaryAnglePigeonSignal(StatusSignal<?> signal, BusChain busChain) {
		return Phoenix6ThreadSignalBuilder.buildAuxiliary(signal, busChain.getOdometryFrequencyHertz(), AngleUnit.DEGREES, busChain);
	}

	private static AngleSignal buildAuxiliaryAnglePigeonSignal(StatusSignal<?> signal, ThreadedAngleSignal signalSlope, BusChain busChain) {
		return Phoenix6ThreadSignalBuilder
			.buildAuxiliary(signal, signalSlope, busChain.getOdometryFrequencyHertz(), AngleUnit.DEGREES, busChain);
	}

	private static DoubleSignal buildAuxiliaryDoublePigeonSignal(StatusSignal<?> signal, BusChain busChain) {
		return Phoenix6ThreadSignalBuilder.buildAuxiliary(signal, busChain.getOdometryFrequencyHertz(), busChain);
	}

	static IMUSignals buildThreadedSignals(Pigeon2IMU pigeon2imu) {
		BusChain bus = pigeon2imu.getDevice().getBusChain();
		ThreadedAngleSignal angularVelocityXWorld = buildAuxiliaryAnglePigeonSignal(pigeon2imu.getDevice().getAngularVelocityXWorld(), bus);
		ThreadedAngleSignal angularVelocityYWorld = buildAuxiliaryAnglePigeonSignal(pigeon2imu.getDevice().getAngularVelocityYWorld(), bus);
		ThreadedAngleSignal angularVelocityZWorld = buildAuxiliaryAnglePigeonSignal(pigeon2imu.getDevice().getAngularVelocityZWorld(), bus);
		return new IMUSignals(
			buildAuxiliaryAnglePigeonSignal(pigeon2imu.getDevice().getRoll(), angularVelocityXWorld, bus),
			buildAuxiliaryAnglePigeonSignal(pigeon2imu.getDevice().getPitch(), angularVelocityYWorld, bus),
			buildAuxiliaryAnglePigeonSignal(pigeon2imu.getDevice().getYaw(), angularVelocityZWorld, bus),
			angularVelocityXWorld,
			angularVelocityYWorld,
			angularVelocityZWorld,
			buildAuxiliaryDoublePigeonSignal(pigeon2imu.getDevice().getAccelerationX(), bus),
			buildAuxiliaryDoublePigeonSignal(pigeon2imu.getDevice().getAccelerationY(), bus),
			buildAuxiliaryDoublePigeonSignal(pigeon2imu.getDevice().getAccelerationZ(), bus)
		);
	}

}
