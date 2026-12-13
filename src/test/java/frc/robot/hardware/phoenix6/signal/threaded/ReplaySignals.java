package frc.robot.hardware.phoenix6.signal.threaded;

import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.LogTable;

/** Build the same signal wrappers as REPLAY without registering a CAN device. */
public final class ReplaySignals {

	private ReplaySignals() {}

	public static ThreadedAngleSignal angle(String name, double... times) {
		Angle2d[] values = new Angle2d[times.length];
		for (int i = 0; i < values.length; i++) {
			values[i] = Angle2d.fromDegrees(name.equals("Yaw") ? i + 1 : 0);
		}
		return angle(name, times, values);
	}

	public static ThreadedAngleSignal angle(String name, double[] times, Angle2d... values) {
		LogTable table = new LogTable(0);
		table.put(name, values.length > 0 ? values[values.length - 1] : new Angle2d());
		table.put(name + "Samples", values);
		table.put(name + "FrameCount", times.length);
		table.put(name + "Timestamps", times);
		ThreadedAngleSignal signal = new ThreadedAngleSignal(name, null, AngleUnit.DEGREES, null);
		signal.fromLog(table);
		return signal;
	}

	public static ThreadedDoubleSignal acceleration(double... times) {
		LogTable table = new LogTable(0);
		table.put("AccelerationSamples", new double[times.length]);
		table.put("AccelerationFrameCount", times.length);
		table.put("AccelerationTimestamps", times);
		ThreadedDoubleSignal signal = new ThreadedDoubleSignal("Acceleration", null, null);
		signal.fromLog(table);
		return signal;
	}
}
