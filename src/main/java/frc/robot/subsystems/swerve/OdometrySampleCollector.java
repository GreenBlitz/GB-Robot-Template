package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.imu.IMUWrapper;
import frc.robot.poseestimator.OdometryData;
import frc.robot.subsystems.swerve.module.Modules;

import java.util.Optional;

/** Pairs each wheel frame with the same IMU slot, keeping the previous Pigeon orientation through a blip. */
final class OdometrySampleCollector {

	private Rotation3d lastOrientation = Rotation3d.kZero;
	private double lastYawTime = Double.NaN;
	private boolean[] staleYaw = new boolean[0];
	private int staleCount;

	OdometryData[] collect(Modules modules, IMUWrapper imu) {
		int sampleCount = modules.getNumberOfOdometrySamples();
		OdometryData[] frames = new OdometryData[sampleCount];
		double[] wheelTimes = modules.getOdometryTimestampsSeconds();
		double[] yawTimes = imu.getYawSignal().getTimestamps();
		staleYaw = new boolean[sampleCount];
		staleCount = 0;

		for (int i = 0; i < sampleCount; i++) {
			double time = wheelTimes[i];
			if (!imu.isEmpty()) {
				Optional<Rotation3d> orientation = imu.isConnected() ? imu.getOdometryOrientation(i) : Optional.empty();
				if (orientation.isPresent() && (Double.isNaN(lastYawTime) || yawTimes[i] > lastYawTime)) {
					lastOrientation = orientation.get();
					lastYawTime = yawTimes[i];
					time = lastYawTime;
				} else {
					// This wheel sample is new even though the Pigeon heading is held.
					staleYaw[i] = true;
					staleCount++;
				}
			}
			frames[i] = new OdometryData(
				time,
				modules.getWheelPositions(i),
				modules.getOdometryStates(i),
				imu.isEmpty() ? Optional.empty() : Optional.of(lastOrientation),
				imu.isEmpty() || !imu.isConnected() ? Optional.empty() : imu.getOdometryAccelerationG(i)
			);
		}
		return frames;
	}

	boolean[] staleYaw() {
		return staleYaw;
	}

	int staleCount() {
		return staleCount;
	}

	double lastYawTime() {
		return lastYawTime;
	}

}
