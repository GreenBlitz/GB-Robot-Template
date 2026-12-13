package frc.robot.hardware.phoenix6.imu;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Timestamp;
import frc.robot.RobotConstants;
import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.IIMU;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.hardware.phoenix6.signal.Phoenix6LatencySignal;
import frc.robot.hardware.phoenix6.Phoenix6Device;

public class Pigeon2IMU extends Phoenix6Device implements IIMU {

	private static final double MAX_SIGNAL_AGE_SECONDS = 5.0 / RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ;
	private final Pigeon2Wrapper imu;
	private double lastYawTime = Double.NEGATIVE_INFINITY;
	private double lastRateTime = Double.NEGATIVE_INFINITY;

	public Pigeon2IMU(String logPath, Pigeon2Wrapper imu) {
		super(logPath, imu.getBusChain());
		this.imu = imu;
		imu.optimizeBusUtilization();
	}

	@Override
	public void setYaw(Angle2d yaw) {
		imu.setYaw(yaw);
	}

	@Override
	public boolean hasFreshYaw(InputSignal<Angle2d> yaw) {
		// Threaded signals already validate both sources per slot. A regular signal timestamps
		// its extrapolated value at the loop time, even if the underlying CAN data is unchanged.
		if (!(yaw instanceof Phoenix6LatencySignal position)) {
			return true;
		}
		double yawTime = freshTimestamp(position.getSignal());
		double rateTime = freshTimestamp(position.getSlopeSignal());
		if (!(yawTime > lastYawTime && rateTime > lastRateTime)) {
			return false;
		}
		lastYawTime = yawTime;
		lastRateTime = rateTime;
		return true;
	}

	private static double freshTimestamp(StatusSignal<?> signal) {
		Timestamp timestamp = signal.getAllTimestamps().getSystemTimestamp();
		double age = timestamp.getLatency();
		return signal.getStatus().isOK() && timestamp.isValid() && timestamp.getTime() > 0 && age >= -0.005 && age <= MAX_SIGNAL_AGE_SECONDS
			? timestamp.getTime()
			: Double.NaN;
	}

	@Override
	public Pigeon2Wrapper getDevice() {
		return imu;
	}

}
