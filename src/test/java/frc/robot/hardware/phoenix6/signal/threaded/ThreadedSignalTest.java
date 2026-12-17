package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.hal.HAL;
import frc.robot.hardware.phoenix6.BusChain;
import frc.utils.time.TimeUtil;
import frc.robot.hardware.interfaces.BufferedInputSignal;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.littletonrobotics.junction.LogTable;

import static org.junit.jupiter.api.Assertions.*;

class ThreadedSignalTest {

	@ParameterizedTest
	@CsvSource({"ROBORIO, 100", "CHASSIS, 250"})
	void persistentAuxiliaryExceptionLeavesWheelFramesAvailableOnBothThreads(BusChain bus, double expectedHertz) throws InterruptedException {
		HAL.initialize(500, 0);
		assertEquals(expectedHertz, bus.getOdometryFrequencyHertz());
		try (var motor = new TalonFX(29, bus.getCANBus())) {
			var position = motor.getPosition().clone();
			var worker = new Phoenix6SignalThread(bus);
			var auxiliary = worker.createQueue();
			var wheels = worker.createQueue();
			var broken = new ThreadedAngleSignal("Auxiliary", position, AngleUnit.ROTATIONS, auxiliary) {
				@Override
				public double captureValue(double time) {
					throw new IllegalStateException("Persistent sampler failure");
				}
			};
			var healthy = new ThreadedAngleSignal("Position", position, AngleUnit.ROTATIONS, wheels);
			worker.registerSignal(auxiliary, broken, SignalRequirement.AUXILIARY, bus.getOdometryFrequencyHertz(), true, position);
			worker.registerSignal(wheels, healthy, SignalRequirement.ESSENTIAL, bus.getOdometryFrequencyHertz(), true, position);
			TimeUtil.updateCycleTime(1);
			try {
				motor.getSimState().setRawRotorPosition(4);
				awaitWheelFrame(worker, wheels, auxiliary, 4);
				assertTrue(worker.isAlive());
				assertEquals(expectedHertz, position.getAppliedUpdateFrequency(), 0.01);
			} finally {
				worker.interrupt();
				worker.join(2000);
			}
			assertFalse(worker.isAlive());
			motor.getSimState().setRawRotorPosition(9);
			awaitWheelFrame(worker, wheels, auxiliary, 9);
		}
	}

	private static void awaitWheelFrame(Phoenix6SignalThread worker, SignalSampleQueue wheels, SignalSampleQueue auxiliary, double expected)
		throws InterruptedException {
		long start = System.nanoTime();
		while (System.nanoTime() - start < 2_000_000_000L) {
			worker.updateCycleSamples();
			double[] positions = wheels.getCycleValues();
			if (positions.length > 0 && Math.abs(positions[positions.length - 1] - expected) < 1e-3) {
				assertEquals(positions.length, auxiliary.getCycleTimestampsSeconds().length);
				assertTrue(Double.isNaN(auxiliary.getCycleTimestampsSeconds()[positions.length - 1]));
				return;
			}
			Thread.sleep(10);
		}
		fail("No healthy wheel frame at " + expected + " turns");
	}

	// The bus normally drains all the queues once per robot loop.
	private static class RunningQueue extends SignalSampleQueue {
		RunningQueue() {
			super(null);
		}

		@Override
		boolean isThreadStarted() {
			return true;
		}
	}

	@Test
	void startingThreadOnFirstPeriodicDoesNotRepeatBootSample() {
		SignalSampleQueue queue = new SignalSampleQueue(null) {
			private boolean started;

			@Override
			void drainBufferedSamples() {
				started = true;
				super.drainBufferedSamples();
			}

			@Override
			boolean isThreadStarted() {
				return started;
			}
		};
		ThreadedAngleSignal position = new ThreadedAngleSignal("Position", null, AngleUnit.ROTATIONS, queue) {
			@Override
			protected void updateDirectSample() {
				history.setDirectSample(Angle2d.fromRotations(7), 1);
			}
		};
		LogTable log = new LogTable(0);
		position.toLog(log);
		assertEquals(1, position.getFrameCount());
		assertEquals(7, position.asArray()[0].getRotations(), 1e-9);
		queue.drainBufferedSamples();
		position.toLog(log);
		assertEquals(0, position.getFrameCount());
		assertEquals(7, position.asArray()[0].getRotations(), 1e-9);
		queue.insertFrame(7.25, 1.004, true);
		queue.drainBufferedSamples();
		position.toLog(log);
		assertEquals(1, position.getFrameCount());
		assertEquals(7.25, position.asArray()[0].getRotations(), 1e-9);
	}

	@Test
	void staleReadingKeepsItsSlotAndLastGoodValueThroughReplay() {
		RunningQueue queue = new RunningQueue();
		ThreadedAngleSignal live = new ThreadedAngleSignal("Position", null, AngleUnit.ROTATIONS, queue);
		queue.insertFrame(12.25, 1.0, true);
		queue.insertFrame(13.75, 1.004, true);
		queue.insertFrame(99, 1.008, false);
		queue.drainBufferedSamples();
		LogTable log = new LogTable(0);
		live.toLog(log);
		ThreadedAngleSignal replay = new ThreadedAngleSignal("Position", null, AngleUnit.ROTATIONS, null);
		replay.fromLog(log);

		for (ThreadedAngleSignal signal : new ThreadedAngleSignal[] {live, replay}) {
			assertEquals(3, signal.getFrameCount());
			assertEquals(12.25, signal.asArray()[0].getRotations(), 1e-9);
			assertEquals(13.75, signal.getLatestValue().getRotations(), 1e-9);
			assertEquals(1.004, signal.getTimestamp());
			assertTrue(BufferedInputSignal.hasFrame(signal, 1));
			assertFalse(BufferedInputSignal.hasFrame(signal, 2));
		}
	}

	@Test
	void emptyCycleRetainsLatestWithoutReplayingMovement() {
		RunningQueue queue = new RunningQueue();
		ThreadedDoubleSignal live = new ThreadedDoubleSignal("Acceleration", null, queue);
		queue.insertFrame(3.5, 1, true);
		queue.drainBufferedSamples();
		LogTable log = new LogTable(0);
		live.toLog(log);
		assertEquals(1, live.getFrameCount());
		queue.drainBufferedSamples();
		live.toLog(log);
		ThreadedDoubleSignal replay = new ThreadedDoubleSignal("Acceleration", null, null);
		replay.fromLog(log);
		for (ThreadedDoubleSignal signal : new ThreadedDoubleSignal[] {live, replay}) {
			assertEquals(0, signal.getFrameCount());
			assertEquals(3.5, signal.asArray()[0]);
			assertFalse(BufferedInputSignal.hasFrame(signal, 0));
		}
	}

	@Test
	void scalarLogAndMalformedBatchHaveDifferentFrameCounts() {
		ThreadedAngleSignal yaw = new ThreadedAngleSignal("Yaw", null, AngleUnit.DEGREES, null);
		LogTable log = new LogTable(0);
		log.put("Yaw", Angle2d.fromDegrees(42));
		yaw.fromLog(log);
		assertFalse(yaw.hasSampleHistory());
		assertEquals(1, yaw.getFrameCount());
		assertEquals(42, yaw.asArray()[0].getDegrees(), 1e-9);
		log.put("YawSamples", new Angle2d[] {new Angle2d()});
		log.put("YawTimestamps", new double[] {1, 2});
		yaw.fromLog(log);
		assertTrue(yaw.hasSampleHistory());
		assertEquals(0, yaw.getFrameCount());
		assertEquals(2, yaw.getSlotCount());
		assertEquals(42, yaw.getLatestValue().getDegrees(), 1e-9);
	}

	@Test
	void overflowDropsOldestValueAndMatchingTimestamp() {
		RunningQueue queue = new RunningQueue();
		for (int i = 0; i <= SignalSampleQueue.CAPACITY; i++) {
			assertEquals(i == SignalSampleQueue.CAPACITY, queue.insertFrame(i, 1000 + i, true));
		}
		queue.drainBufferedSamples();
		assertEquals(SignalSampleQueue.CAPACITY, queue.getCycleValues().length);
		for (int i = 0; i < SignalSampleQueue.CAPACITY; i++) {
			assertEquals(i + 1, queue.getCycleValues()[i]);
			assertEquals(1001 + i, queue.getCycleTimestampsSeconds()[i]);
		}
	}
}
