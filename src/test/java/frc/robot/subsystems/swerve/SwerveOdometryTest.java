package frc.robot.subsystems.swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.hardware.phoenix6.signal.threaded.ReplaySignals;
import frc.robot.hardware.phoenix6.signal.threaded.ThreadedAngleSignal;
import frc.utils.angle2d.Angle2d;
import frc.robot.imu.IMUSignals;
import frc.robot.imu.IMUWrapper;
import frc.robot.imu.factories.SimulationIMUBuilder;
import frc.robot.poseestimator.OdometryData;
import frc.robot.subsystems.swerve.module.Modules;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class SwerveOdometryTest {

	private final OdometrySampleCollector collector = new OdometrySampleCollector();

	private static class Wheels extends Modules {
		private final double[] times;

		Wheels(double... times) {
			super("Test");
			this.times = times;
		}

		@Override
		public int getNumberOfOdometrySamples() {
			return times.length;
		}

		@Override
		public double[] getOdometryTimestampsSeconds() {
			return times;
		}

		@Override
		public SwerveModulePosition[] getWheelPositions(int index) {
			return new SwerveModulePosition[] {new SwerveModulePosition(index, Rotation2d.kZero)};
		}

		@Override
		public SwerveModuleState[] getOdometryStates(int index) {
			return new SwerveModuleState[] {new SwerveModuleState(index, Rotation2d.kZero)};
		}
	}

	private static IMUWrapper imu(boolean connected, double... times) {
		return imu(connected, times, times);
	}

	private static IMUWrapper imu(boolean connected, double[] times, double[] accelerationTimes) {
		return imu(connected, times, accelerationTimes, times);
	}

	private static IMUWrapper imu(boolean connected, double[] times, double[] accelerationTimes, double[] tiltTimes) {
		return imu(connected, ReplaySignals.angle("Yaw", times), accelerationTimes, tiltTimes);
	}

	private static IMUWrapper yaw(double time, double degrees) {
		double[] times = {time};
		return imu(true, ReplaySignals.angle("Yaw", times, Angle2d.fromDegrees(degrees)), times, times);
	}

	private static IMUWrapper imu(boolean connected, ThreadedAngleSignal yaw, double[] accelerationTimes, double[] tiltTimes) {
		IMUSignals sim = SimulationIMUBuilder.buildSignals();
		var acceleration = ReplaySignals.acceleration(accelerationTimes);
		IMUSignals signals = new IMUSignals(
			ReplaySignals.angle("Roll", tiltTimes), ReplaySignals.angle("Pitch", tiltTimes), yaw,
			sim.rollAngularVelocitySignal(), sim.pitchAngularVelocitySignal(), sim.yawAngularVelocitySignal(),
			acceleration, acceleration, acceleration
		);
		return new IMUWrapper(SimulationIMUBuilder.buildIMU("Test"), signals) {
			@Override
			public boolean isEmpty() {
				return false;
			}

			@Override
			public boolean isConnected() {
				return connected;
			}
		};
	}

	@Test
	void validYawSurvivesStaleTiltAndAcceleration() {
		double[] missing = {Double.NaN, Double.NaN};
		IMUWrapper imu = imu(true, new double[] {1, 2}, missing, missing);
		OdometryData[] frames = collector.collect(new Wheels(1, 2), imu);
		assertEquals(Math.toRadians(2), frames[1].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertTrue(frames[1].getIMU3DAccelerationG().isEmpty());
	}

	@Test
	void simulationUsesOnlyWheelData() {
		IMUWrapper sim = new IMUWrapper(SimulationIMUBuilder.buildIMU("Test"), SimulationIMUBuilder.buildSignals());
		OdometryData[] frames = collector.collect(new Wheels(0.02), sim);
		assertEquals(1, frames.length);
		assertEquals(0.02, frames[0].getTimestampSeconds());
		assertTrue(frames[0].getIMUOrientation().isEmpty());
		assertTrue(frames[0].getIMU3DAccelerationG().isEmpty());
	}

	@Test
	void missingMiddleSlotKeepsEarlierYawAndResumesOnTheNextSlot() {
		IMUWrapper imu = imu(true, new double[] {1, Double.NaN, 3}, new double[] {Double.NaN, 2, 3});
		OdometryData[] frames = collector.collect(new Wheels(1, 2, 3), imu);
		assertEquals(3, frames.length);
		assertTrue(frames[0].getIMU3DAccelerationG().isEmpty());
		assertTrue(frames[1].getIMU3DAccelerationG().isPresent());
		assertEquals(2, frames[1].getTimestampSeconds());
		assertEquals(Math.toRadians(1), frames[1].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertEquals(Math.toRadians(3), frames[2].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertArrayEquals(new boolean[] {false, true, false}, collector.staleYaw());
	}

	@Test
	void healthyBatchesMatchByIndex() {
		double[] times = {0.004, 0.008, 0.012, 0.016, 0.020};
		OdometryData[] frames = collector.collect(new Wheels(times), imu(true, times));
		assertEquals(5, frames.length);
		for (int i = 0; i < frames.length; i++) {
			assertEquals(times[i], frames[i].getTimestampSeconds());
			assertEquals(Math.toRadians(i + 1), frames[i].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		}
		assertEquals(0, collector.staleCount());
	}

	@Test
	void oneSecondBlipEmitsAll250WheelFramesImmediatelyAndNeverReplaysThem() {
		collector.collect(new Wheels(0), yaw(0, 30));
		int received = 0;
		for (int cycle = 0; cycle < 50; cycle++) {
			double[] times = new double[5];
			for (int i = 0; i < 5; i++) {
				times[i] = (cycle * 5 + i + 1) * 0.004;
			}
			IMUWrapper missing = cycle < 25 ? imu(false, times) : imu(true, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
			OdometryData[] frames = collector.collect(new Wheels(times), missing);
			assertEquals(5, frames.length);
			assertEquals(5, collector.staleCount());
			assertEquals(0, collector.lastYawTime());
			for (int i = 0; i < frames.length; i++) {
				assertEquals(++received * 0.004, frames[i].getTimestampSeconds());
				assertEquals(i, frames[i].getWheelPositions()[0].distanceMeters);
				assertEquals(i, frames[i].getWheelStates()[0].speedMetersPerSecond);
				assertEquals(Math.toRadians(30), frames[i].getIMUOrientation().orElseThrow().getZ(), 1e-9);
				assertTrue(collector.staleYaw()[i]);
			}
		}
		assertEquals(250, received);
		OdometryData[] recovery = collector.collect(new Wheels(1.004), yaw(1.004, 90));
		assertEquals(1, recovery.length);
		assertEquals(Math.PI / 2, recovery[0].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertEquals(0, collector.staleCount());
		assertEquals(1.004, collector.lastYawTime());
		assertEquals(0, collector.collect(new Wheels(), imu(true)).length);
	}

	@Test
	void aSustainedHoldIsVisibleUntilMeasuredYawReturns() {
		collector.collect(new Wheels(0), yaw(0, 30));
		collector.collect(new Wheels(0.004), imu(false, 0.004));
		assertFalse(collector.isYawDegraded());
		collector.collect(new Wheels(0.020), imu(false, 0.020));
		assertTrue(collector.isYawDegraded());
		collector.collect(new Wheels(), imu(true));
		assertTrue(collector.isYawDegraded());
		collector.collect(new Wheels(0.024), yaw(0.024, 40));
		assertFalse(collector.isYawDegraded());
	}

	@Test
	void absentYawSlotsDoNotTruncateWheelBatch() {
		collector.collect(new Wheels(1), yaw(1, 12));
		OdometryData[] frames = collector.collect(new Wheels(2, 3), imu(true));
		assertEquals(2, frames.length);
		assertArrayEquals(new boolean[] {true, true}, collector.staleYaw());
		assertEquals(Math.toRadians(12), frames[1].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertTrue(frames[1].getIMU3DAccelerationG().isEmpty());
	}

	@Test
	void repeatedYawTimeCannotRefreshHeldHeading() {
		collector.collect(new Wheels(1), yaw(1, 45));
		OdometryData[] frames = collector.collect(new Wheels(1.02), yaw(1, 99));
		assertEquals(Math.PI / 4, frames[0].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertEquals(1.02, frames[0].getTimestampSeconds());
		assertEquals(1, collector.staleCount());
	}

	@Test
	void missingFirstYawHoldsEstimatorSeedUntilAValidFrameArrives() {
		collector.seedOrientation(yaw(1, 63).getLatestOrientation());
		OdometryData first = collector.collect(new Wheels(2), imu(true, Double.NaN))[0];
		assertEquals(Math.toRadians(63), first.getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertTrue(collector.isYawDegraded());
		assertTrue(Double.isNaN(collector.lastYawTime()));
		OdometryData next = collector.collect(new Wheels(3), yaw(3, 70))[0];
		assertEquals(Math.toRadians(70), next.getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertFalse(collector.isYawDegraded());
	}

	@Test
	void truncatedSlotsAndBadTimestampsCountOnceEach() {
		Wheels shortBatch = new Wheels(1, 2, 2) {
			@Override
			public int getMaxOdometryFrameCount() {
				return 5;
			}
		};
		assertEquals(2, collector.collect(shortBatch, imu(true, 1, 2, 2)).length);
		assertEquals(3, collector.invalidCount());
		collector.collect(new Wheels(), imu(true));
		assertEquals(0, collector.invalidCount());
	}

	@Test
	void disconnectedAtStartupIsFlaggedAndNeverRequestsWheelHeading() {
		OdometryData[] frames = collector.collect(new Wheels(1), imu(false, 1));
		assertEquals(0, frames[0].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertEquals(1, collector.staleCount());
		assertTrue(Double.isNaN(collector.lastYawTime()));
		assertEquals(Math.toRadians(10), collector.collect(new Wheels(2), yaw(2, 10))[0].getIMUOrientation().orElseThrow().getZ(), 1e-9);
	}

	@Test
	void invalidAndRepeatedWheelTimesCannotAdvanceYawOrShiftSlots() {
		double[] times = {1, Double.NaN, 1, 0.9, 2};
		OdometryData[] frames = collector.collect(new Wheels(times), imu(true, times));
		assertEquals(2, frames.length);
		assertEquals(3, collector.invalidCount());
		assertEquals(4, frames[1].getWheelPositions()[0].distanceMeters);
		assertEquals(Math.toRadians(5), frames[1].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		assertArrayEquals(new boolean[] {false, false}, collector.staleYaw());
		assertEquals(0, collector.collect(new Wheels(2), imu(true, 2)).length);
	}

	@Test
	void emptyWheelCycleDoesNotCreateOdometry() {
		assertEquals(0, collector.collect(new Wheels(), imu(true, 1)).length);
		assertEquals(0, collector.staleYaw().length);
	}
}
