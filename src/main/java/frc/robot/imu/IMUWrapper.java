package frc.robot.imu;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.RobotConstants;
import frc.robot.Robot;
import frc.robot.hardware.empties.EmptyIMU;
import frc.robot.hardware.interfaces.BufferedInputSignal;
import frc.robot.hardware.interfaces.IIMU;
import frc.robot.hardware.interfaces.InputSignal;
import frc.utils.Angle3d;
import frc.utils.TimedValue;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

import java.util.Optional;

public class IMUWrapper {

	private final IIMU imu;
	private final IMUSignals imuSignals;
	private final YawStatusAutoLogged yawStatus = new YawStatusAutoLogged();

	public IMUWrapper(IIMU imu, IMUSignals imuSignals) {
		this.imu = imu;
		this.imuSignals = imuSignals;
	}

	public boolean isEmpty() {
		return imu instanceof EmptyIMU;
	}

	public boolean isConnected() {
		return imu.isConnected();
	}

	public InputSignal<Angle2d> getYawSignal() {
		return imuSignals.yawSignal();
	}

	public Angle3d getLatestAngularVelocities() {
		return imuSignals.getLatestAngularVelocity();
	}

	public Rotation3d[] getAllOrientations() {
		return imuSignals.getAllOrientations();
	}

	public Rotation3d getOrientation(int index) {
		return imuSignals.getOrientation(index);
	}

	public Translation3d getAccelerationG(int index) {
		return imuSignals.getAccelerationG(index);
	}

	public Optional<Rotation3d> getOdometryOrientation(int index) {
		if (!yawStatus.regularYawFresh || !BufferedInputSignal.hasFrame(imuSignals.yawSignal(), index)) {
			return Optional.empty();
		}
		// A missing auxiliary tilt slot holds the last reading. Only measured yaw can supply heading.
		Rotation3d orientation = getOrientation(index);
		return Double.isFinite(orientation.getZ()) ? Optional.of(orientation) : Optional.empty();
	}

	public Optional<Translation3d> getOdometryAccelerationG(int index) {
		if (
			!BufferedInputSignal.hasFrame(imuSignals.xAccelerationGSignal(), index)
				|| !BufferedInputSignal.hasFrame(imuSignals.yAccelerationGSignal(), index)
				|| !BufferedInputSignal.hasFrame(imuSignals.zAccelerationGSignal(), index)
		) {
			return Optional.empty();
		}
		return Optional.of(getAccelerationG(index));
	}

	public Rotation3d getLatestOrientation() {
		return imuSignals.getLatestOrientation();
	}

	public Translation3d[] getAllAccelerationsG() {
		return imuSignals.getAllAccelerationsG();
	}

	public Translation3d getLatestAccelerationG() {
		return imuSignals.getLatestAccelerationG();
	}

	public Translation3d getLatestAccelerationMetersPerSecondSquared() {
		return getLatestAccelerationG().times(RobotConstants.G);
	}

	public TimedValue<Angle2d> getWrappedYaw() {
		TimedValue<Angle2d> latestYaw = getYawSignal().getLatestTimedValue();
		Angle2d latestAbsoluteYaw = Angle2d.fromRadians(MathUtil.angleModulus(latestYaw.getValue().getRadians()));
		return new TimedValue<>(latestAbsoluteYaw, latestYaw.getTimestamp());
	}


	public void setYaw(Angle2d yaw) {
		imu.setYaw(yaw);
	}

	public void updateIMU() {
		imu.updateInputs(
			imuSignals.pitchSignal(),
			imuSignals.rollSignal(),
			imuSignals.yawSignal(),
			imuSignals.rollAngularVelocitySignal(),
			imuSignals.pitchAngularVelocitySignal(),
			imuSignals.yawAngularVelocitySignal(),
			imuSignals.xAccelerationGSignal(),
			imuSignals.yAccelerationGSignal(),
			imuSignals.zAccelerationGSignal()
		);
		if (!isEmpty()) {
			if (!Robot.ROBOT_TYPE.isReplay()) {
				yawStatus.regularYawFresh = imu.hasFreshYaw(getYawSignal());
			}
			Logger.processInputs(imu.getLogPath() + "YawStatus", yawStatus);
		}
		Logger.recordOutput(imu.getLogPath() + "Acceleration", getLatestAccelerationMetersPerSecondSquared());
		Logger.recordOutput(imu.getLogPath() + "isConnected", isConnected());
	}

}
