package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import frc.robot.Robot;
import frc.robot.hardware.interfaces.BufferedInputSignal;
import frc.robot.hardware.signal.DoubleSignal;
import frc.utils.TimedValue;
import org.littletonrobotics.junction.LogTable;

import java.util.Arrays;

public class ThreadedDoubleSignal extends DoubleSignal implements BufferedInputSignal<Double>, ThreadedSignalSampler {

	private static final double[] EMPTY_SAMPLES = {};

	private final StatusSignal<?> signal;
	private final ThreadedSampleHistory<Double> history;

	ThreadedDoubleSignal(String name, StatusSignal<?> signal, SignalSampleQueue sampleQueue) {
		super(name);
		this.signal = signal;
		TimedValue<Double> latest = getLatestTimedValue();
		if (!Robot.ROBOT_TYPE.isReplay() && signal != null) {
			latest.setValue(signal.getValueAsDouble());
			if (ThreadedSignalSampler.hasMeasurementTime(signal.getTimestamp())) {
				latest.setTimestamp(Utils.currentTimeToFPGATime(signal.getTimestamp().getTime()));
			}
		}
		history = new ThreadedSampleHistory<>(sampleQueue, latest, Double[]::new, Double::valueOf);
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
	public Double getFrameValue(int index, double frameTimestampSeconds) {
		return history.frameValue(index, frameTimestampSeconds);
	}

	@Override
	protected void updateValue(TimedValue<Double> timedValue) {
		if (!Robot.ROBOT_TYPE.isReplay()) {
			history.update();
		}
	}

	@Override
	public void toLog(LogTable table) {
		updateValue(getLatestTimedValue());
		table.put(getName(), getLatestValue());
		table.put(
			getName() + "Samples",
			getFrameCount() == 0 ? EMPTY_SAMPLES : Arrays.stream(asArray()).mapToDouble(Double::doubleValue).toArray()
		);
		history.writeTiming(table, getName());
	}

	@Override
	public void fromLog(LogTable table) {
		Double liveValue = table.get(getName(), getLatestValue());
		Double[] values = Arrays.stream(table.get(getName() + "Samples", new double[0])).boxed().toArray(Double[]::new);
		history.restore(table, getName(), liveValue, values);
	}

}
