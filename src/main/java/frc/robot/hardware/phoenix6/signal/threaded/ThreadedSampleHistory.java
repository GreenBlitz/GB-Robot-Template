package frc.robot.hardware.phoenix6.signal.threaded;

import frc.utils.TimedValue;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.LogTable;

import java.util.Arrays;
import java.util.function.DoubleFunction;
import java.util.function.IntFunction;

class ThreadedSampleHistory<T> {

	private static final double[] EMPTY_TIMESTAMPS = {};

	private final SignalSampleQueue queue;
	private final TimedValue<T> latest;
	private final IntFunction<T[]> newArray;
	private final DoubleFunction<T> convert;
	private T[] values;
	private double[] timestampsSeconds;
	private double[] sourceTimesSeconds = {};
	private boolean[] fresh = {};
	private int frameCount;
	private boolean legacyHistory;
	private long replayCycleMicros = Long.MIN_VALUE;
	private T previousValue;
	private double previousTimeSeconds;

	ThreadedSampleHistory(SignalSampleQueue queue, TimedValue<T> latest, IntFunction<T[]> newArray, DoubleFunction<T> convert) {
		this.queue = queue;
		this.latest = latest;
		this.newArray = newArray;
		this.convert = convert;
		showLatest();
	}

	void showLatest() {
		values = newArray.apply(1);
		values[0] = latest.getValue();
		timestampsSeconds = new double[] {latest.getTimestamp()};
	}

	void update() {
		queue.updateCycleSamples();
		if (Double.isFinite(queue.getCycleLatestTimeSeconds())) {
			latest.setValue(convert.apply(queue.getCycleLatestValue()));
			latest.setTimestamp(queue.getCycleLatestTimeSeconds());
		}
		double[] rawValues = queue.getCycleValues();
		frameCount = rawValues.length;
		sourceTimesSeconds = queue.getCycleSourceTimesSeconds();
		fresh = queue.getCycleFreshSamples();
		if (frameCount == 0) {
			showLatest();
			return;
		}
		values = newArray.apply(frameCount);
		for (int i = 0; i < frameCount; i++) {
			values[i] = convert.apply(rawValues[i]);
		}
		timestampsSeconds = queue.getCycleTimestampsSeconds();
	}

	void writeTiming(LogTable table, String name) {
		table.put(name + "FrameCount", frameCount);
		table.put(name + "LatestTimestamp", latest.getTimestamp());
		table.put(name + "Timestamps", frameCount == 0 ? EMPTY_TIMESTAMPS : timestampsSeconds);
		table.put(name + "SourceTimestamps", sourceTimesSeconds);
		table.put(name + "Fresh", fresh);
	}

	void restore(LogTable table, String name, T liveValue, T[] recordedValues) {
		if (table.getTimestamp() != replayCycleMicros) {
			previousValue = latest.getValue();
			previousTimeSeconds = latest.getTimestamp();
			replayCycleMicros = table.getTimestamp();
		}
		latest.setValue(liveValue);
		boolean hasCount = table.get(name + "FrameCount") != null;
		boolean hasSamples = table.get(name + "Samples") != null;
		legacyHistory = !hasCount && hasSamples;
		if (!hasCount && !hasSamples) {
			latest.setTimestamp(TimeUtil.getCurrentTimeSeconds());
			frameCount = 1;
			showLatest();
			return;
		}
		double[] times = table.get(name + "Timestamps", new double[0]);
		boolean paired = times.length == recordedValues.length && times.length > 0;
		double lastTimeSeconds = paired ? times[times.length - 1] : previousTimeSeconds;
		latest.setTimestamp(table.get(name + "LatestTimestamp", lastTimeSeconds));
		frameCount = table.get(name + "FrameCount", recordedValues.length);
		if (
			!paired
				|| frameCount != recordedValues.length
				|| (legacyHistory && recordedValues.length == 1 && lastTimeSeconds <= previousTimeSeconds)
		) {
			frameCount = 0;
		}
		sourceTimesSeconds = table.get(name + "SourceTimestamps", new double[0]);
		fresh = table.get(name + "Fresh", new boolean[0]);
		if (frameCount == 0) {
			showLatest();
		} else {
			values = recordedValues;
			timestampsSeconds = times;
		}
	}

	int frameCount() {
		return frameCount;
	}

	T[] values() {
		return values;
	}

	double[] timestampsSeconds() {
		return timestampsSeconds;
	}

	T frameValue(int index, double frameTimeSeconds) {
		if (!legacyHistory && values.length == 1) {
			return values[0];
		}
		if (!legacyHistory && index < values.length) {
			return values[index];
		}
		int match = Arrays.binarySearch(timestampsSeconds, frameTimeSeconds);
		int preceding = match >= 0 ? match : -match - 2;
		return preceding >= 0 ? values[preceding] : previousValue;
	}

}
