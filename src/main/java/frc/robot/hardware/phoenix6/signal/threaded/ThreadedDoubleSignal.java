package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.StatusSignal;
import frc.robot.Robot;
import frc.robot.hardware.interfaces.BufferedInputSignal;
import frc.robot.hardware.signal.DoubleSignal;
import frc.utils.TimedValue;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.LogTable;

import java.util.Arrays;

public class ThreadedDoubleSignal extends DoubleSignal implements BufferedInputSignal<Double>, ThreadedSignalSampler {

	private static final double[] EMPTY_SAMPLES = {};

	private final StatusSignal<?> signal;
	private final ThreadedSampleHistory<Double> history;

	ThreadedDoubleSignal(String name, StatusSignal<?> signal, SignalSampleQueue sampleQueue) {
		super(name);
		this.signal = signal;
		this.history = new ThreadedSampleHistory<>(name, sampleQueue, getLatestTimedValue(), Double[]::new, Double::valueOf);
	}

	private void updateDirectSample() {
		if (signal != null) {
			history.setDirectSample(signal.getValueAsDouble(), TimeUtil.getCurrentTimeSeconds() - signal.getTimestamp().getLatency());
		}
	}

	@Override
	public StatusSignal<?> getSignal() {
		return signal;
	}

	@Override
	public Double[] asArray() {
		return history.values();
	}

	@Override
	public double[] getTimestamps() {
		return history.timestampsSeconds();
	}

	@Override
	public int getFrameCount() {
		return history.frameCount();
	}

	@Override
	protected void updateValue(TimedValue<Double> timedValue) {
		if (Robot.ROBOT_TYPE.isReplay()) {
			return;
		}
		if (!history.isThreadStarted()) {
			history.updateCycle();
			if (!history.isThreadStarted()) {
				updateDirectSample();
				return;
			}
		}
		history.update();
	}

	@Override
	public void toLog(LogTable table) {
		updateValue(getLatestTimedValue());
		table.put(getName(), getLatestValue());
		double[] rawValues = history.rawValues();
		double[] samples = getFrameCount() == 0
			? EMPTY_SAMPLES
			: (rawValues.length == getFrameCount() ? rawValues : new double[] {getLatestValue()});
		table.put(history.samplesKey(), samples);
		history.writeTiming(table);
	}

	@Override
	public void fromLog(LogTable table) {
		Double liveValue = table.get(getName(), getLatestValue());
		Double[] values = Arrays.stream(table.get(history.samplesKey(), EMPTY_SAMPLES)).boxed().toArray(Double[]::new);
		history.restore(table, liveValue, values);
	}

}
