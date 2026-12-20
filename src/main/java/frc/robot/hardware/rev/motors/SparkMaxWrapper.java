package frc.robot.hardware.rev.motors;

import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkMax;
import frc.robot.hardware.rev.REVUtil;
import frc.utils.Conversions;
import frc.utils.angle2d.Angle2d;

public class SparkMaxWrapper extends SparkMax {

	private static final int DEFAULT_APPLY_CONFIG_RETRIES = 1;

	public SparkMaxWrapper(SparkMaxDeviceID deviceID) {
		super(deviceID.id(), deviceID.type());
		applyConfiguration(new SparkMaxConfiguration().withResetMode(com.revrobotics.ResetMode.kResetSafeParameters));
	}

	public double getVoltage() {
		return getAppliedOutput() * getBusVoltage();
	}

	public Angle2d getVelocityAPS() {
		return Angle2d.fromRotations(Conversions.perMinuteToPerSecond(getEncoder().getVelocity()));
	}

	public REVLibError applyConfiguration(SparkMaxConfiguration configuration, int numberOfTries) {
		return REVUtil.checkWithRetry(
			() -> super.configure(configuration.getSparkMaxConfig(), configuration.getResetMode(), configuration.getPersistMode()),
			numberOfTries
		);
	}

	public REVLibError applyConfiguration(SparkMaxConfiguration configuration) {
		return applyConfiguration(configuration, DEFAULT_APPLY_CONFIG_RETRIES);
	}

	public REVLibError setPosition(Angle2d position, int numberOfTries) {
		return REVUtil.checkWithRetry(() -> getEncoder().setPosition(position.getRotations()), numberOfTries);
	}

	public REVLibError setPosition(Angle2d position) {
		return setPosition(position, DEFAULT_APPLY_CONFIG_RETRIES);
	}

}
