package frc.robot.hardware.phoenix6.signal.threaded;

import frc.robot.hardware.phoenix6.signal.threaded.Phoenix6SignalThread.ThreadState;
import org.littletonrobotics.junction.Logger;

/** Main-loop calculations shared by the robot and replay. */
final class SignalThreadHealth {

	private static final double FREQUENCY_WINDOW_SECONDS = 1.0;
	private static final int STALLED_CYCLE_THRESHOLD = 5;

	private final SignalThreadInputs inputs;
	private boolean wasRunning;
	private int consecutiveEmptyCycles;
	private int validUpdatesInWindow;
	private double windowStartTimeSeconds = Double.NaN;
	private double effectiveFrequencyHz;
	private long degradedUpdatesTotal;
	private long failedUpdatesTotal;
	private long samplerExceptions;
	private long droppedBatchesTotal;

	SignalThreadHealth(SignalThreadInputs inputs) {
		this.inputs = inputs;
	}

	void update(double cycleTimeSeconds) {
		// Allow the worker its first cycle to produce a frame.
		consecutiveEmptyCycles = inputs.running && wasRunning && !hasUpdates() ? consecutiveEmptyCycles + 1 : 0;
		wasRunning = inputs.running;
		degradedUpdatesTotal += inputs.degradedUpdatesLastCycle;
		failedUpdatesTotal += inputs.failedUpdatesLastCycle;
		samplerExceptions += inputs.samplerExceptionsLastCycle;
		droppedBatchesTotal += inputs.droppedBatchesLastCycle;

		if (!Double.isFinite(windowStartTimeSeconds)) {
			windowStartTimeSeconds = cycleTimeSeconds;
		}
		validUpdatesInWindow += inputs.validUpdatesLastCycle;
		double elapsedSeconds = cycleTimeSeconds - windowStartTimeSeconds;
		if (elapsedSeconds >= FREQUENCY_WINDOW_SECONDS) {
			effectiveFrequencyHz = validUpdatesInWindow / elapsedSeconds;
			validUpdatesInWindow = 0;
			windowStartTimeSeconds = cycleTimeSeconds;
		}
	}

	boolean hasUpdates() {
		return inputs.validUpdatesLastCycle > 0;
	}

	boolean isStalled() {
		return inputs.running && consecutiveEmptyCycles >= STALLED_CYCLE_THRESHOLD;
	}

	boolean isDegraded() {
		return inputs.mainLoopFallback || inputs.consecutiveFailedBatches > 0 || inputs.degradedUpdatesLastCycle > 0;
	}

	ThreadState state() {
		if (!inputs.started) {
			return ThreadState.NOT_STARTED;
		}
		if (inputs.faulted) {
			return ThreadState.FAULTED;
		}
		if (!inputs.running) {
			return ThreadState.STOPPED;
		}
		if (isDegraded() || consecutiveEmptyCycles > 0) {
			return ThreadState.DEGRADED;
		}
		return ThreadState.RUNNING;
	}

	void log(String logPath) {
		Logger.recordOutput(logPath + "/State", state().name());
		Logger.recordOutput(logPath + "/OdometryValid", hasUpdates());
		Logger.recordOutput(logPath + "/Degraded", isDegraded());
		Logger.recordOutput(logPath + "/ConsecutiveEmptyCycles", consecutiveEmptyCycles);
		Logger.recordOutput(logPath + "/EffectiveFrequencyHz", effectiveFrequencyHz);
		Logger.recordOutput(logPath + "/DegradedUpdatesTotal", degradedUpdatesTotal);
		Logger.recordOutput(logPath + "/FailedUpdatesTotal", failedUpdatesTotal);
		Logger.recordOutput(logPath + "/SamplerExceptions", samplerExceptions);
		Logger.recordOutput(logPath + "/DroppedBatchesTotal", droppedBatchesTotal);
	}

}
