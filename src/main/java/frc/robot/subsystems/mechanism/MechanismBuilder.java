package frc.robot.subsystems.mechanism;

import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.rev.motors.SparkMaxDeviceID;
import frc.robot.subsystems.mechanism.talonfx.NeedsGainsStage;
import frc.robot.subsystems.mechanism.talonfx.TalonFXMechanismBuilder;

/**
 * Entry point for building mechanisms. Building is done in stages, where later stages unlock more options than earlier ones. The type of the
 * device ID picks the controller, and each controller has its own stages:
 *
 * <pre>{@code
 *
 * // TalonFX: gains unlock closed-loop builds, motion magic constants unlock motion magic builds
 * DynamicMotionMagicArm hood = MechanismBuilder.withController(IDs.TalonFXIDs.HOOD)
 * 	.withInverted()
 * 	.withGearRatio(30)
 * 	.withSlotsConfig(REAL_SLOT, SIMULATION_SLOT)
 * 	.withMotionMagic(maxVelocity, maxAcceleration)
 * 	.buildDynamicArm(LOG_PATH);
 *
 * // SparkMax: rollers only
 * Roller intake = MechanismBuilder.withController(IDs.SparkMaxIDs.INTAKE).withCurrentLimit(30).buildRoller(LOG_PATH);
 * }</pre>
 *
 * A build method only exists on a stage once the constants it needs have been set, so calling one that isn't configured is a compile error and
 * not a runtime failure.
 */
public final class MechanismBuilder {

	private MechanismBuilder() {}

	public static NeedsGainsStage withController(Phoenix6DeviceID deviceID) {
		return TalonFXMechanismBuilder.start(deviceID);
	}

	public static SparkMAXMechanismBuilder.BuilderStage withController(SparkMaxDeviceID deviceID) {
		return SparkMAXMechanismBuilder.start(deviceID);
	}

}
