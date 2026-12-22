package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.imu.IMUWrapper;
import frc.robot.poseestimator.OdometryData;
import frc.robot.subsystems.swerve.module.Modules;
import frc.utils.time.TimeUtil;

import java.util.Arrays;
import java.util.Optional;

/** Pairs each wheel frame with the same IMU slot, keeping the previous Pigeon orientation through a blip. */
final class OdometrySampleCollector {

	private Rotation3d lastOrientation = Rotation3d.kZero;
	private double lastFrameTime = Double.NEGATIVE_INFINITY;
	private double lastYawTime = Double.NaN;
	private boolean[] staleYaw = new boolean[0];
	private int staleCount;
	private int invalidCount;

	/** Match the estimator's starting heading without marking a wheel frame as measured. */
	void seedOrientation(Rotation3d orientation) {
		if (Double.isFinite(orientation.getZ())) {
			lastOrientation = orientation;
		}
	}

	OdometryData[] collect(Modules modules, IMUWrapper imu) {
		int sampleCount = modules.getNumberOfOdometrySamples();
		OdometryData[] frames = new OdometryData[sampleCount];
		double[] wheelTimes = modules.getOdometryTimestampsSeconds();
		double[] yawTimes = imu.getYawSignal().getTimestamps();
		staleYaw = new boolean[sampleCount];
		staleCount = 0;
		// Count a missing slot once, even when several wheels are missing that same slot.
		invalidCount = Math.max(0, modules.getMaxOdometryFrameCount() - sampleCount);
		int accepted = 0;

		for (int i = 0; i < sampleCount; i++) {
			double time = wheelTimes[i];
			if (!Double.isFinite(time) || time <= lastFrameTime || !modules.hasOdometryFrame(i, time)) {
				invalidCount++;
				continue;
			}
			lastFrameTime = time;
			if (!imu.isEmpty()) {
				Optional<Rotation3d> orientation = imu.isConnected() ? imu.getOdometryOrientation(i) : Optional.empty();
				if (orientation.isPresent() && yawTimes[i] == time) {
					lastOrientation = orientation.get();
					lastYawTime = yawTimes[i];
				} else {
					// This wheel sample is new even though the Pigeon heading is held.
					staleYaw[accepted] = true;
					staleCount++;
				}
			}
			frames[accepted++] = new OdometryData(
				time,
				modules.getWheelPositions(i),
				modules.getOdometryStates(i),
				imu.isEmpty() ? Optional.empty() : Optional.of(lastOrientation),
				imu.isEmpty() || !imu.isConnected() ? Optional.empty() : imu.getOdometryAccelerationG(i)
			);
		}
		if (accepted != sampleCount) {
			staleYaw = Arrays.copyOf(staleYaw, accepted);
			return Arrays.copyOf(frames, accepted);
		}
		return frames;
	}

	/** Allow brief gaps, but expose a held heading after one nominal control cycle. */
	boolean isYawDegraded() {
		return !Double.isFinite(lastYawTime) || lastFrameTime - lastYawTime >= TimeUtil.DEFAULT_CYCLE_TIME_SECONDS;
	}

	int invalidCount() {
		return invalidCount;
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
