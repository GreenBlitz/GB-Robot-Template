package frc.robot.hardware.interfaces;

public interface BufferedInputSignal<T> extends InputSignal<T> {

	int getFrameCount();

	static int frameCount(InputSignal<?> signal) {
		return signal instanceof BufferedInputSignal<?> buffered ? buffered.getFrameCount() : signal.asArray().length;
	}

	static <T> T frameValue(InputSignal<T> signal, int index) {
		T[] values = signal.asArray();
		return values[Math.min(index, values.length - 1)];
	}

}
