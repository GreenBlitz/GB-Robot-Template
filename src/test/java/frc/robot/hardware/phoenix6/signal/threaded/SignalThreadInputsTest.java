package frc.robot.hardware.phoenix6.signal.threaded;

import frc.robot.hardware.phoenix6.signal.threaded.Phoenix6SignalThread.ThreadState;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

import static org.junit.jupiter.api.Assertions.*;

class SignalThreadInputsTest {

	@Test
	void replayRestoresWorkerObservationsAndRecomputesHealth() {
		var live = new SignalThreadInputsAutoLogged();
		live.started = true;
		live.running = true;
		live.isCANFD = true;
		live.isTimesyncActive = true;
		live.frequencyConfigOK = true;
		live.minAppliedFrequencyHz = 250;
		live.validUpdatesLastCycle = 5;
		live.droppedBatchesLastCycle = 1;
		live.samplerExceptionsLastCycle = 2;
		live.failedUpdatesLastCycle = 3;

		var table = new LogTable(0);
		live.toLog(table);
		for (String key : new String[] {"State", "OdometryValid", "Degraded", "ConsecutiveEmptyCycles", "TargetFrequencyHz",
			"EffectiveFrequencyHz", "RegisteredSignalsCount", "FailedUpdatesTotal", "DroppedBatchesTotal", "SamplerExceptions"}) {
			assertNull(table.get(key), key);
		}

		// A previous version wrote these conclusions as inputs. They must not override the new code.
		table.put("State", "FAULTED");
		table.put("OdometryValid", false);
		table.put("Degraded", true);
		table.put("ConsecutiveEmptyCycles", 12);
		var replay = new SignalThreadInputsAutoLogged();
		var health = new SignalThreadHealth(replay);
		replay.fromLog(table);
		health.update(1);
		assertTrue(replay.isCANFD);
		assertTrue(replay.isTimesyncActive);
		assertTrue(replay.frequencyConfigOK);
		assertEquals(250, replay.minAppliedFrequencyHz);
		assertEquals(5, replay.validUpdatesLastCycle);
		assertEquals(1, replay.droppedBatchesLastCycle);
		assertEquals(2, replay.samplerExceptionsLastCycle);
		assertEquals(3, replay.failedUpdatesLastCycle);
		assertEquals(ThreadState.RUNNING, health.state());
		assertTrue(health.hasUpdates());
		assertFalse(health.isDegraded());
		assertFalse(health.isStalled());

		live.degradedUpdatesLastCycle = 1;
		live.toLog(table);
		replay.fromLog(table);
		health.update(1.02);
		assertEquals(ThreadState.DEGRADED, health.state());
		assertTrue(health.hasUpdates());
		assertTrue(health.isDegraded());
	}

	@Test
	void stallUsesSuccessiveEmptyCyclesAndRecoversOnNewData() {
		var replay = new SignalThreadInputsAutoLogged();
		var health = new SignalThreadHealth(replay);
		var table = new LogTable(0);
		replay.fromLog(table);
		health.update(0);
		assertEquals(ThreadState.NOT_STARTED, health.state());

		table.put("Started", true);
		table.put("Running", true);
		for (int i = 0; i <= 5; i++) {
			replay.fromLog(table);
			health.update(1 + i * 0.02);
			assertEquals(i == 0 ? ThreadState.RUNNING : ThreadState.DEGRADED, health.state());
			assertEquals(i == 5, health.isStalled());
			assertFalse(health.hasUpdates());
		}
		table.put("ValidUpdatesLastCycle", 2);
		replay.fromLog(table);
		health.update(1.12);
		assertFalse(health.isStalled());
		assertEquals(ThreadState.RUNNING, health.state());
	}

	@Test
	void replayDistinguishesRejectedBatchesFallbackAndWorkerFaults() {
		var replay = new SignalThreadInputsAutoLogged();
		var health = new SignalThreadHealth(replay);
		var table = new LogTable(0);
		table.put("Started", true);
		table.put("Running", true);
		table.put("ConsecutiveFailedBatches", 2);
		replay.fromLog(table);
		health.update(1);
		assertTrue(health.isDegraded());
		assertEquals(ThreadState.DEGRADED, health.state());

		table.put("ConsecutiveFailedBatches", 0);
		table.put("Running", false);
		table.put("MainLoopFallback", true);
		replay.fromLog(table);
		health.update(1.02);
		assertEquals(ThreadState.STOPPED, health.state());
		assertTrue(health.isDegraded());

		table.put("Faulted", true);
		table.put("FaultMessage", "Worker failure");
		replay.fromLog(table);
		health.update(1.04);
		assertEquals(ThreadState.FAULTED, health.state());
		assertEquals("Worker failure", replay.faultMessage);
	}

}
