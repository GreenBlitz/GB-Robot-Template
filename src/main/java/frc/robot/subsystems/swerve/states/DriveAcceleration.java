package frc.robot.subsystems.swerve.states;

import edu.wpi.first.math.filter.SlewRateLimiter;
import frc.robot.subsystems.swerve.factories.constants.RealSwerveConstants;
import frc.robot.subsystems.swerve.module.ModuleUtil;

public enum DriveAcceleration {

	DEFAULT(
		RealSwerveConstants.ACCELERATION_AT_12_VOLTS_METERS_PER_SECOND_SQUARED
	),

	SKID_PREVENTION(
			RealSwerveConstants.MODULE_SKID_PREVENTION_ACCELERATION_LIMIT_METERS_PER_SECOND_SQUARED
	);

	private final double[] maxAccelerationsMetersPerSecondSquared;
	private final SlewRateLimiter[] slewRateLimiters;

	DriveAcceleration(
		double frontLeftAccelerationLimitMetersPerSecondSquared,
		double frontRightAccelerationLimitMetersPerSecondSquared,
		double backLeftAccelerationLimitMetersPerSecondSquared,
		double backRightAccelerationLimitMetersPerSecondSquared
	) {
		maxAccelerationsMetersPerSecondSquared = new double[] {
			frontLeftAccelerationLimitMetersPerSecondSquared,
			frontRightAccelerationLimitMetersPerSecondSquared,
			backLeftAccelerationLimitMetersPerSecondSquared,
			backRightAccelerationLimitMetersPerSecondSquared};

		slewRateLimiters = createLimiters();
	}

	DriveAcceleration(double moduleAccelerationLimitMetersPerSecondSquared) {
		this(moduleAccelerationLimitMetersPerSecondSquared, moduleAccelerationLimitMetersPerSecondSquared, moduleAccelerationLimitMetersPerSecondSquared, moduleAccelerationLimitMetersPerSecondSquared);
	}

	private SlewRateLimiter[] createLimiters() {
		SlewRateLimiter[] limiters = new SlewRateLimiter[maxAccelerationsMetersPerSecondSquared.length];
		for (int i = 0; i < limiters.length; i++) {
			limiters[i] = new SlewRateLimiter(maxAccelerationsMetersPerSecondSquared[i], -maxAccelerationsMetersPerSecondSquared[i], 0);
		}
		return limiters;
	}

	public SlewRateLimiter[] getSlewRateLimiters() {
		return slewRateLimiters;
	}

	public SlewRateLimiter getSlewRateLimiter(ModuleUtil.ModulePosition modulePosition) {
		return slewRateLimiters[modulePosition.getIndex()];
	}

	public double getMaxAccelerationMetersPerSecondSquared(ModuleUtil.ModulePosition modulePosition) {
		return maxAccelerationsMetersPerSecondSquared[modulePosition.getIndex()];
	}

	public double getMaxAccelerationMetersPerSecondSquared(int index) {
		return maxAccelerationsMetersPerSecondSquared[index];
	}

	public void resetLimiters(double frontLeftSpeed, double frontRightSpeed, double backLeftSpeed, double backRightSpeed) {
		slewRateLimiters[0].reset(frontLeftSpeed);
		slewRateLimiters[1].reset(frontRightSpeed);
		slewRateLimiters[2].reset(backLeftSpeed);
		slewRateLimiters[3].reset(backRightSpeed);
	}

}
