package frc.robot.hardware.phoenix6.signal.threaded;

import frc.utils.TimedValue;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.LogTable;

import java.util.function.DoubleFunction;
import java.util.function.IntFunction;

class ThreadedSampleHistory<T> {

	private static final double[] EMPTY_TIMESTAMPS = {};

	private final SignalSampleQueue queue;
	private final TimedValue<T> latest;
	private final IntFunction<T[]> newArray;
	private final DoubleFunction<T> convert;
	private final String samplesKey;
	private final String frameCountKey;
	private final String latestTimestampKey;
	private final String timestampsKey;

	private T[] values;
	private double[] timestampsSeconds;
	private double[] rawValues = EMPTY_TIMESTAMPS;
	private int frameCount;
	private int malformedSlots;
	private boolean hasSampleHistory = true;

	ThreadedSampleHistory(String name, SignalSampleQueue queue, TimedValue<T> latest, IntFunction<T[]> newArray, DoubleFunction<T> convert) {
		this.queue = queue;
		this.latest = latest;
		this.newArray = newArray;
		this.convert = convert;
		this.samplesKey = name + "Samples";
		this.frameCountKey = name + "FrameCount";
		this.latestTimestampKey = name + "LatestTimestamp";
		this.timestampsKey = name + "Timestamps";
		showLatest();
	}

	String samplesKey() {
		return samplesKey;
	}

	void setDirectSample(T value, double timestampSeconds) {
		latest.setValue(value);
		latest.setTimestamp(timestampSeconds);
		frameCount = 1;
		rawValues = EMPTY_TIMESTAMPS;
		showLatest();
	}

	private void showLatest() {
		values = newArray.apply(1);
		values[0] = latest.getValue();
		timestampsSeconds = new double[] {latest.getTimestamp()};
	}

	/** Returns false only during startup, when the signal still needs a direct read. */
	boolean updateIfStarted() {
		if (queue == null || !queue.isThreadStarted()) {
			return false;
		}
		if (Double.isFinite(queue.getCycleLatestTimeSeconds())) {
			latest.setValue(convert.apply(queue.getCycleLatestValue()));
			latest.setTimestamp(queue.getCycleLatestTimeSeconds());
		}
		rawValues = queue.getCycleValues();
		frameCount = rawValues.length;
		if (frameCount == 0) {
			showLatest();
			return true;
		}
		values = newArray.apply(frameCount);
		for (int i = 0; i < frameCount; i++) {
			values[i] = convert.apply(rawValues[i]);
		}
		timestampsSeconds = queue.getCycleTimestampsSeconds();
		return true;
	}

	void writeTiming(LogTable table) {
		table.put(frameCountKey, frameCount);
		table.put(latestTimestampKey, latest.getTimestamp());
		table.put(timestampsKey, frameCount == 0 ? EMPTY_TIMESTAMPS : timestampsSeconds);
	}

	void restore(LogTable table, T liveValue, T[] recordedValues) {
		malformedSlots = 0;
		latest.setValue(liveValue);
		boolean hasCount = table.get(frameCountKey) != null;
		boolean hasSamples = table.get(samplesKey) != null;
		hasSampleHistory = hasCount || hasSamples || table.get(timestampsKey) != null;
		if (!hasSampleHistory) {
			latest.setTimestamp(TimeUtil.getCurrentTimeSeconds());
			frameCount = 1;
			showLatest();
			return;
		}
		double[] times = table.get(timestampsKey, EMPTY_TIMESTAMPS);
		boolean paired = times.length == recordedValues.length && times.length > 0;
		double fallbackTimestamp = paired ? times[times.length - 1] : TimeUtil.getCurrentTimeSeconds();
		latest.setTimestamp(table.get(latestTimestampKey, fallbackTimestamp));
		frameCount = table.get(frameCountKey, recordedValues.length);
		if (!paired || frameCount != recordedValues.length) {
			malformedSlots = Math.max(frameCount, Math.max(times.length, recordedValues.length));
			frameCount = 0;
		}
		if (frameCount == 0) {
			showLatest();
		} else {
			values = recordedValues;
			timestampsSeconds = times;
		}
	}

	boolean hasSampleHistory() {
		return hasSampleHistory;
	}

	int slotCount() {
		return Math.max(frameCount, malformedSlots);
	}

	int frameCount() {
		return frameCount;
	}

	T[] values() {
		return values;
	}

	double[] rawValues() {
		return rawValues;
	}

	double[] timestampsSeconds() {
		return timestampsSeconds;
	}

}
