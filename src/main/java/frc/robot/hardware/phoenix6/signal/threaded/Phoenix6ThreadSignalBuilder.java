package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import frc.robot.Robot;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.hardware.phoenix6.Phoenix6Util;
import frc.utils.AngleUnit;

public class Phoenix6ThreadSignalBuilder {

	public static final double ODOMETRY_FREQUENCY_HERTZ = 250;

	private static final int UPDATE_FREQUENCY_RETRIES = 5;

	private record ClonedSignal(StatusSignal<?> signal, boolean frequencyConfigured) {}

	private static boolean setFrequencyWithRetry(StatusSignal<?> signal, double frequencyHertz) {
		if (Robot.ROBOT_TYPE.isReplay()) {
			return true;
		}
		return Phoenix6Util.checkStatusCodeWithRetry(() -> signal.setUpdateFrequency(frequencyHertz), UPDATE_FREQUENCY_RETRIES).isOK();
	}

	private static ClonedSignal cloneWithFrequency(StatusSignal<?> signal, double frequencyHertz) {
		StatusSignal<?> signalClone = signal.clone();
		boolean configured = setFrequencyWithRetry(signalClone, frequencyHertz);
		return new ClonedSignal(signalClone, configured);
	}

	private static void refreshIfActive(BaseStatusSignal... signals) {
		if (!Robot.ROBOT_TYPE.isReplay()) {
			BaseStatusSignal.refreshAll(signals);
		}
	}

	public static ThreadedDoubleSignal build(StatusSignal<?> signal, double frequencyHertz, BusChain busChain) {
		return buildDouble(signal, frequencyHertz, busChain, SignalRequirement.ESSENTIAL);
	}

	public static ThreadedDoubleSignal buildAuxiliary(StatusSignal<?> signal, double frequencyHertz, BusChain busChain) {
		return buildDouble(signal, frequencyHertz, busChain, SignalRequirement.AUXILIARY);
	}

	public static ThreadedAngleSignal build(StatusSignal<?> signal, double frequencyHertz, AngleUnit angleUnit, BusChain busChain) {
		return buildAngle(signal, frequencyHertz, angleUnit, busChain, SignalRequirement.ESSENTIAL);
	}

	public static ThreadedAngleSignal buildAuxiliary(StatusSignal<?> signal, double frequencyHertz, AngleUnit angleUnit, BusChain busChain) {
		return buildAngle(signal, frequencyHertz, angleUnit, busChain, SignalRequirement.AUXILIARY);
	}

	public static ThreadedLatencySignal build(
		StatusSignal<?> signal,
		ThreadedAngleSignal signalSlope,
		double frequencyHertz,
		AngleUnit angleUnit,
		BusChain busChain
	) {
		return buildLatency(signal, signalSlope, frequencyHertz, angleUnit, busChain, SignalRequirement.ESSENTIAL);
	}

	public static ThreadedLatencySignal buildAuxiliary(
		StatusSignal<?> signal,
		ThreadedAngleSignal signalSlope,
		double frequencyHertz,
		AngleUnit angleUnit,
		BusChain busChain
	) {
		return buildLatency(signal, signalSlope, frequencyHertz, angleUnit, busChain, SignalRequirement.AUXILIARY);
	}

	private static ThreadedDoubleSignal buildDouble(
		StatusSignal<?> signal,
		double frequencyHertz,
		BusChain busChain,
		SignalRequirement requirement
	) {
		ClonedSignal cloned = cloneWithFrequency(signal, frequencyHertz);
		refreshIfActive(cloned.signal());
		Phoenix6SignalThread thread = Phoenix6SignalThread.getOrCreate(busChain);
		SignalSampleQueue queue = thread.createQueue();
		ThreadedDoubleSignal threadedSignal = new ThreadedDoubleSignal(cloned.signal().getName(), cloned.signal(), queue);
		thread.registerSignal(queue, threadedSignal, requirement, frequencyHertz, cloned.frequencyConfigured(), cloned.signal());
		return threadedSignal;
	}

	private static ThreadedAngleSignal buildAngle(
		StatusSignal<?> signal,
		double frequencyHertz,
		AngleUnit angleUnit,
		BusChain busChain,
		SignalRequirement requirement
	) {
		ClonedSignal cloned = cloneWithFrequency(signal, frequencyHertz);
		refreshIfActive(cloned.signal());
		Phoenix6SignalThread thread = Phoenix6SignalThread.getOrCreate(busChain);
		SignalSampleQueue queue = thread.createQueue();
		ThreadedAngleSignal threadedSignal = new ThreadedAngleSignal(cloned.signal().getName(), cloned.signal(), angleUnit, queue);
		thread.registerSignal(queue, threadedSignal, requirement, frequencyHertz, cloned.frequencyConfigured(), cloned.signal());
		return threadedSignal;
	}

	private static ThreadedLatencySignal buildLatency(
		StatusSignal<?> signal,
		ThreadedAngleSignal signalSlope,
		double frequencyHertz,
		AngleUnit angleUnit,
		BusChain busChain,
		SignalRequirement requirement
	) {
		ClonedSignal cloned = cloneWithFrequency(signal, frequencyHertz);
		StatusSignal<?> slopeSignal = signalSlope.getSignal();
		boolean slopeConfigured = setFrequencyWithRetry(slopeSignal, frequencyHertz);
		refreshIfActive(cloned.signal(), slopeSignal);
		Phoenix6SignalThread thread = Phoenix6SignalThread.getOrCreate(busChain);
		SignalSampleQueue queue = thread.createQueue();
		ThreadedLatencySignal threadedSignal = new ThreadedLatencySignal(
			cloned.signal().getName(),
			cloned.signal(),
			slopeSignal,
			angleUnit,
			queue
		);
		thread.registerSignal(
			queue,
			threadedSignal,
			requirement,
			frequencyHertz,
			cloned.frequencyConfigured() && slopeConfigured,
			cloned.signal(),
			slopeSignal
		);
		return threadedSignal;
	}

}
