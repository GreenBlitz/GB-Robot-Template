package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.StatusSignal;
import frc.robot.Robot;
import frc.robot.hardware.interfaces.BufferedInputSignal;
import frc.robot.hardware.signal.AngleSignal;
import frc.utils.AngleUnit;
import frc.utils.TimedValue;
import frc.utils.angle2d.Angle2d;
import frc.utils.time.TimeUtil;
import org.littletonrobotics.junction.LogTable;

public class ThreadedAngleSignal extends AngleSignal implements BufferedInputSignal<Angle2d>, ThreadedSignalSampler {

	private static final Angle2d[] EMPTY_SAMPLES = {};

	protected final StatusSignal<?> signal;
	protected final ThreadedSampleHistory<Angle2d> history;

	ThreadedAngleSignal(String name, StatusSignal<?> signal, AngleUnit angleUnit, SignalSampleQueue sampleQueue) {
		super(name, angleUnit);
		this.signal = signal;
		this.history = new ThreadedSampleHistory<>(name, sampleQueue, getLatestTimedValue(), Angle2d[]::new, angleUnit::toAngle2d);
	}

	protected void updateDirectSample() {
		if (signal != null) {
			history.setDirectSample(
				angleUnit.toAngle2d(signal.getValueAsDouble()),
				TimeUtil.getCurrentTimeSeconds() - signal.getTimestamp().getLatency()
			);
		}
	}

	@Override
	public StatusSignal<?> getSignal() {
		return signal;
	}

	@Override
	public Angle2d[] asArray() {
		return history.values();
	}

	@Override
	public double[] getTimestamps() {
		return history.timestampsSeconds();
	}

	@Override
	public boolean hasSampleHistory() {
		return history.hasSampleHistory();
	}

	@Override
	public int getSlotCount() {
		return history.slotCount();
	}

	@Override
	public int getFrameCount() {
		return history.frameCount();
	}

	@Override
	protected void updateValue(TimedValue<Angle2d> timedValue) {
		if (!Robot.ROBOT_TYPE.isReplay() && !history.updateIfStarted()) {
			updateDirectSample();
		}
	}

	@Override
	public void toLog(LogTable table) {
		updateValue(getLatestTimedValue());
		table.put(getName(), getLatestValue());
		table.put(history.samplesKey(), getFrameCount() == 0 ? EMPTY_SAMPLES : asArray());
		history.writeTiming(table);
	}

	@Override
	public void fromLog(LogTable table) {
		Angle2d liveValue = table.get(getName(), new Angle2d());
		Angle2d[] values = table.get(history.samplesKey(), EMPTY_SAMPLES);
		history.restore(table, liveValue, values);
	}

}
