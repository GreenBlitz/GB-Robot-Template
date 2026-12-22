package frc.robot.hardware.interfaces;

public interface BufferedInputSignal<T> extends InputSignal<T> {

	/** Number of frame slots this cycle, excluding the latest-value fallback on an empty cycle. */
	int getFrameCount();

	/** Includes malformed replay slots for diagnostics only. */
	int getSlotCount();

	static int slotCount(InputSignal<?> signal) {
		return signal instanceof BufferedInputSignal<?> buffered && buffered.hasSampleHistory() ? buffered.getSlotCount() : 0;
	}

	/** Scalar-only replay logs use the ordinary odometry path. */
	boolean hasSampleHistory();

	static boolean isBuffered(InputSignal<?> signal) {
		return signal instanceof BufferedInputSignal<?> buffered && buffered.hasSampleHistory();
	}

	static int frameCount(InputSignal<?> signal) {
		return signal instanceof BufferedInputSignal<?> buffered ? buffered.getFrameCount() : signal.asArray().length;
	}

	/** Auxiliary signals keep their slot with a NaN timestamp when a wheel frame arrives without a fresh reading. */
	static boolean hasFrame(InputSignal<?> signal, int index) {
		if (signal instanceof BufferedInputSignal<?> buffered) {
			return index >= 0 && index < buffered.getFrameCount() && Double.isFinite(buffered.getTimestamps()[index]);
		}
		return index == 0 && Double.isFinite(signal.getTimestamp());
	}

	static <T> T frameValue(InputSignal<T> signal, int index) {
		T[] values = signal.asArray();
		return values[Math.min(index, values.length - 1)];
	}

}
