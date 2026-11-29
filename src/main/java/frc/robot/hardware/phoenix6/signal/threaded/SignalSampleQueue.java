package frc.robot.hardware.phoenix6.signal.threaded;

import frc.utils.time.TimeUtil;

class SignalSampleQueue {

	static final int CAPACITY = 100;
	private static final double[] EMPTY_DOUBLES = {};
	private static final boolean[] EMPTY_FLAGS = {};

	private final Phoenix6SignalThread thread;
	private final double[] bufferedValues;
	private final double[] bufferedTimestampsSeconds;

	private int oldestIndex;
	private int bufferedCount;
	private final double[] sourceTimesSeconds = new double[CAPACITY];
	private final boolean[] freshSamples = new boolean[CAPACITY];
	private double latestValue;
	private double latestTimeSeconds = Double.NaN;
	private double cycleLatestValue;
	private double cycleLatestTimeSeconds = Double.NaN;
	private double[] cycleSourceTimesSeconds = EMPTY_DOUBLES;
	private boolean[] cycleFreshSamples = EMPTY_FLAGS;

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

	void updateLatest(double value, double timestampSeconds) {
		latestValue = value;
		latestTimeSeconds = timestampSeconds;
	}

	boolean insert(double value, double timestampSeconds, double sourceTimestampSeconds, boolean fresh) {
		int writeIndex = (oldestIndex + bufferedCount) % CAPACITY;
		bufferedValues[writeIndex] = value;
		bufferedTimestampsSeconds[writeIndex] = timestampSeconds;
		sourceTimesSeconds[writeIndex] = sourceTimestampSeconds;
		freshSamples[writeIndex] = fresh;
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
			cycleSourceTimesSeconds = EMPTY_DOUBLES;
			cycleFreshSamples = EMPTY_FLAGS;
			cycleValues = EMPTY_DOUBLES;
			cycleTimestampsSeconds = EMPTY_DOUBLES;
			return;
		}

		double[] values = new double[bufferedCount];
		double[] timestampsSeconds = new double[bufferedCount];
		cycleSourceTimesSeconds = new double[bufferedCount];
		cycleFreshSamples = new boolean[bufferedCount];
		for (int i = 0; i < bufferedCount; i++) {
			int bufferIndex = (oldestIndex + i) % bufferedValues.length;
			values[i] = bufferedValues[bufferIndex];
			cycleSourceTimesSeconds[i] = sourceTimesSeconds[bufferIndex];
			cycleFreshSamples[i] = freshSamples[bufferIndex];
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

	double[] getCycleSourceTimesSeconds() {
		return cycleSourceTimesSeconds;
	}

	boolean[] getCycleFreshSamples() {
		return cycleFreshSamples;
	}

}
