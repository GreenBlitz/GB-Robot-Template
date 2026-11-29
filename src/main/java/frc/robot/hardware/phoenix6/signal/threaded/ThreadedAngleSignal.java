package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.utils.AngleUnit;
import frc.robot.Robot;
import frc.robot.hardware.interfaces.BufferedInputSignal;
import frc.robot.hardware.signal.AngleSignal;
import frc.utils.TimedValue;
import org.littletonrobotics.junction.LogTable;

public class ThreadedAngleSignal extends AngleSignal implements BufferedInputSignal<Rotation2d>, ThreadedSignalSampler {

	private static final Rotation2d[] EMPTY_SAMPLES = {};

	protected final StatusSignal<?> signal;
	private final ThreadedSampleHistory<Rotation2d> history;

	ThreadedAngleSignal(String name, StatusSignal<?> signal, AngleUnit angleUnit, SignalSampleQueue sampleQueue) {
		super(name, angleUnit);
		this.signal = signal;
		TimedValue<Rotation2d> latest = getLatestTimedValue();
		if (!Robot.ROBOT_TYPE.isReplay() && signal != null) {
			latest.setValue(angleUnit.toRotation2d(signal.getValueAsDouble()));
			if (ThreadedSignalSampler.hasMeasurementTime(signal.getTimestamp())) {
				latest.setTimestamp(Utils.currentTimeToFPGATime(signal.getTimestamp().getTime()));
			}
		}
		history = new ThreadedSampleHistory<>(sampleQueue, latest, Rotation2d[]::new, angleUnit::toRotation2d);
	}

	protected void setInitialSample(Rotation2d value, double timestampSeconds) {
		getLatestTimedValue().setValue(value);
		getLatestTimedValue().setTimestamp(timestampSeconds);
		history.showLatest();
	}

	@Override
	public StatusSignal<?> getSignal() {
		return signal;
	}

	@Override
	public Rotation2d[] asArray() {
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
	public Rotation2d getFrameValue(int index, double frameTimestampSeconds) {
		return history.frameValue(index, frameTimestampSeconds);
	}

	@Override
	protected void updateValue(TimedValue<Rotation2d> timedValue) {
		if (!Robot.ROBOT_TYPE.isReplay()) {
			history.update();
		}
	}

	@Override
	public void toLog(LogTable table) {
		updateValue(getLatestTimedValue());
		table.put(getName(), getLatestValue());
		table.put(getName() + "Samples", getFrameCount() == 0 ? EMPTY_SAMPLES : asArray());
		history.writeTiming(table, getName());
	}

	@Override
	public void fromLog(LogTable table) {
		Rotation2d liveValue = table.get(getName(), getLatestValue());
		Rotation2d[] values = table.get(getName() + "Samples", new Rotation2d[0]);
		history.restore(table, getName(), liveValue, values);
	}

}
