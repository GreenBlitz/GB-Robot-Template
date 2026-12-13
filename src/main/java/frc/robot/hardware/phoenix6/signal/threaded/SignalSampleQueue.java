package frc.robot.hardware.phoenix6.signal.threaded;

import frc.utils.time.TimeUtil;

class SignalSampleQueue {

	static final int CAPACITY = 100;
	private static final double[] EMPTY_DOUBLES = {};

	private final Phoenix6SignalThread thread;
	private final double[] bufferedValues;
	private final double[] bufferedTimestampsSeconds;

	private int oldestIndex;
	private int bufferedCount;
	private double latestValue;
	private double latestTimeSeconds = Double.NaN;
	private double cycleLatestValue;
	private double cycleLatestTimeSeconds = Double.NaN;

	private double[] cycleValues;
	private double[] cycleTimestampsSeconds;

	SignalSampleQueue(Phoenix6SignalThread thread) {
		this.thread = thread;
		this.bufferedValues = new double[CAPACITY];
		this.bufferedTimestampsSeconds = new double[CAPACITY];
		this.oldestIndex = 0;
		this.bufferedCount = 0;
		this.cycleValues = EMPTY_DOUBLES;
		this.cycleTimestampsSeconds = EMPTY_DOUBLES;
	}

	boolean isThreadStarted() {
		return thread != null && thread.hasStarted();
	}

	void updateLatest(double value, double timestampSeconds) {
		latestValue = value;
		latestTimeSeconds = timestampSeconds;
	}

	boolean insertFrame(double value, double timestampSeconds, boolean fresh) {
		if (fresh) {
			updateLatest(value, timestampSeconds);
		}
		// A stale auxiliary signal still needs a slot so all queues retain the same wheel frame indices.
		// NaN marks that slot as unavailable in both live data and replay without overwriting the latest good reading.
		int writeIndex = (oldestIndex + bufferedCount) % CAPACITY;
		bufferedValues[writeIndex] = latestValue;
		bufferedTimestampsSeconds[writeIndex] = fresh ? timestampSeconds : Double.NaN;
		if (bufferedCount < bufferedValues.length) {
			bufferedCount++;
			return false;
		}
		oldestIndex = (oldestIndex + 1) % bufferedValues.length;
		return true;
	}

	void drainBufferedSamples() {
		cycleLatestValue = latestValue;
		cycleLatestTimeSeconds = latestTimeSeconds;
		if (bufferedCount == 0) {
			cycleValues = EMPTY_DOUBLES;
			cycleTimestampsSeconds = EMPTY_DOUBLES;
			return;
		}

		double[] values = new double[bufferedCount];
		double[] timestampsSeconds = new double[bufferedCount];
		for (int i = 0; i < bufferedCount; i++) {
			int bufferIndex = (oldestIndex + i) % bufferedValues.length;
			values[i] = bufferedValues[bufferIndex];
			timestampsSeconds[i] = bufferedTimestampsSeconds[bufferIndex];
		}
		oldestIndex = 0;
		bufferedCount = 0;
		cycleValues = values;
		cycleTimestampsSeconds = timestampsSeconds;
	}

	void updateCycleSamples() {
		if (thread != null) {
			double cycleStartTimeSeconds = TimeUtil.getCurrentCycleStartingTimeSeconds() > 0
				? TimeUtil.getCurrentCycleStartingTimeSeconds()
				: TimeUtil.getCurrentTimeSeconds();
			thread.updateCycleSamples(cycleStartTimeSeconds);
		}
	}

	double[] getCycleValues() {
		return cycleValues;
	}

	double[] getCycleTimestampsSeconds() {
		return cycleTimestampsSeconds;
	}

	double getCycleLatestTimeSeconds() {
		return cycleLatestTimeSeconds;
	}

	double getCycleLatestValue() {
		return cycleLatestValue;
	}

}
