package frc.robot.hardware.interfaces;

public interface BufferedInputSignal<T> extends InputSignal<T> {

	int getFrameCount();

	T getFrameValue(int index, double frameTimestampSeconds);

	static int frameCount(InputSignal<?> signal) {
		return signal instanceof BufferedInputSignal<?> buffered ? buffered.getFrameCount() : signal.asArray().length;
	}

	static <T> T frameValue(InputSignal<T> signal, int index, double frameTimestampSeconds) {
		return signal instanceof BufferedInputSignal<T> buffered
			? buffered.getFrameValue(index, frameTimestampSeconds)
			: signal.asArray()[index];
	}

}
