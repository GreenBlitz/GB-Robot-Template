package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import frc.utils.AngleUnit;
import frc.utils.time.TimeUtil;

public class ThreadedLatencySignal extends ThreadedAngleSignal {

	private static final double MAX_LATENCY_COMPENSATION_SECONDS = 0.300;

	private final StatusSignal<?> slopeSignal;

	ThreadedLatencySignal(String name, StatusSignal<?> signal, StatusSignal<?> slopeSignal, AngleUnit angleUnit, SignalSampleQueue sampleQueue) {
		super(name, signal, angleUnit, sampleQueue);
		this.slopeSignal = slopeSignal;
	}

	@Override
	protected void updateDirectSample() {
		if (signal != null && slopeSignal != null) {
			history.setDirectSample(
				angleUnit.toAngle2d(BaseStatusSignal.getLatencyCompensatedValueAsDouble(signal, slopeSignal)),
				TimeUtil.getCurrentTimeSeconds()
			);
		}
	}

	@Override
	public double captureValue(double phoenixTimeSeconds) {
		if (!ThreadedSignalSampler.hasMeasurementTime(signal.getTimestamp())) {
			return Double.NaN;
		}
		double latencySeconds = Math.min(MAX_LATENCY_COMPENSATION_SECONDS, phoenixTimeSeconds - signal.getTimestamp().getTime());
		return signal.getValueAsDouble() + slopeSignal.getValueAsDouble() * latencySeconds;
	}

	@Override
	public double valueTimeSeconds(double sourceTimeSeconds, double batchTimestampSeconds) {
		return Double.isFinite(sourceTimeSeconds) ? batchTimestampSeconds : Double.NaN;
	}

}
