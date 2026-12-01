package frc.robot.imu;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.RobotConstants;
import frc.robot.hardware.empties.EmptyIMU;
import frc.robot.hardware.interfaces.IIMU;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.orientation.OrientationSupplier;
import frc.utils.Filter;
import frc.utils.TimedValue;
import org.littletonrobotics.junction.Logger;

public class IMUWrapper implements OrientationSupplier {

	private final IIMU imu;
	private final IMUSignals imuSignals;

	public IMUWrapper(IIMU imu, IMUSignals imuSignals) {
		this.imu = imu;
		this.imuSignals = imuSignals;
	}

	@Override
	public InputSignal<Rotation2d> getYawSignal() {
		return imuSignals.yawSignal();
	}

	@Override
	public Rotation3d getLatestOrientation() {
		return imuSignals.getLatestOrientation();
	}

	@Override
	public Rotation3d[] getAllOrientations() {
		return imuSignals.getAllOrientations();
	}

	@Override
	public Filter isDataReliable() {
		return this::isConnected;
	}

	@Override
	public void setYaw(Rotation2d yaw) {
		imu.setYaw(yaw);
	}

	@Override
	public void setOrientation(Rotation3d orientation) {
		imu.setOrientation(orientation);
	}

	@Override
	public void update() {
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
		Logger.recordOutput(imu.getLogPath() + "Acceleration", getLatestAccelerationMetersPerSecondSquared());
		Logger.recordOutput(imu.getLogPath() + "isConnected", isConnected());
	}

	public Translation3d getLatestAccelerationG() {
		return imuSignals.getLatestAccelerationG();
	}

	public Translation3d getLatestAccelerationMetersPerSecondSquared() {
		return getLatestAccelerationG().times(RobotConstants.G);
	}

	public Translation3d[] getAllAccelerationsG() {
		return imuSignals.getAllAccelerationsG();
	}

	public TimedValue<Rotation2d> getWrappedYaw() {
		TimedValue<Rotation2d> latestYaw = getYawSignal().getLatestTimedValue();
		Rotation2d latestAbsoluteYaw = Rotation2d.fromRadians(MathUtil.angleModulus(latestYaw.getValue().getRadians()));
		return new TimedValue<>(latestAbsoluteYaw, latestYaw.getTimestamp());
	}

	public Rotation2d[] getLatestAngularVelocities() {
		return imuSignals.getLatestAngularVelocity();
	}

	public boolean isEmpty() {
		return imu instanceof EmptyIMU;
	}

	public boolean isConnected() {
		return imu.isConnected();
	}

}
