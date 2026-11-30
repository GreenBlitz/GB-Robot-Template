package frc.robot.subsystems.swerve.states;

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
				backRightAccelerationLimitMetersPerSecondSquared
		};
	}

	DriveAcceleration(double modulesAccelerationLimitMetersPerSecondSquared) {
		maxAccelerationsMetersPerSecondSquared = new double[] {
				modulesAccelerationLimitMetersPerSecondSquared,
				modulesAccelerationLimitMetersPerSecondSquared,
				modulesAccelerationLimitMetersPerSecondSquared,
				modulesAccelerationLimitMetersPerSecondSquared
		};
	}

	public double getMaxAccelerationMetersPerSecondSquared(ModuleUtil.ModulePosition modulePosition) {
		return maxAccelerationsMetersPerSecondSquared[modulePosition.getIndex()];
	}

}