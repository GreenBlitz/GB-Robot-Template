package frc.robot.hardware.phoenix6.signal.threaded;

import com.ctre.phoenix6.Timestamp;
import frc.robot.hardware.phoenix6.signal.SignalGetter;

interface ThreadedSignalSampler extends SignalGetter {

	static boolean hasMeasurementTime(Timestamp timestamp) {
		return timestamp.isValid() && Double.isFinite(timestamp.getTime()) && timestamp.getTime() > 0.0;
	}

	default double captureValue(double phoenixTimeSeconds) {
		return getSignal().getValueAsDouble();
	}

	default double valueTimeSeconds(double sourceTimeSeconds, double frameTimeSeconds) {
		return sourceTimeSeconds;
	}

}
