package frc.robot.subsystems.constants.hood;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import frc.utils.angle2d.Angle2d;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.arm.TalonFXArmBuilder;

public class HoodConstants {

	public static final boolean IS_INVERTED = false;

	public static final FeedbackConfigs FEEDBACK_CONFIGS = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOT = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();

	static {
		FEEDBACK_CONFIGS.RotorToSensorRatio = 1;
		FEEDBACK_CONFIGS.SensorToMechanismRatio = 30.0;

		REAL_SLOT.kP = 600;
		REAL_SLOT.kI = 0;
		REAL_SLOT.kD = 0;
		REAL_SLOT.kS = 0.3;
		REAL_SLOT.kG = 0;
		REAL_SLOT.kV = 0;
		REAL_SLOT.kA = 0;
		REAL_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
		REAL_SLOT.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;

		SIMULATION_SLOT.kP = 150;
		SIMULATION_SLOT.kI = 0;
		SIMULATION_SLOT.kD = 0;
		SIMULATION_SLOT.kG = 0;
		SIMULATION_SLOT.kS = 0;
		SIMULATION_SLOT.GravityType = GravityTypeValue.Arm_Cosine;
	}

	public static final Angle2d MAXIMUM_POSITION = Angle2d.fromDegrees(55);
	public static final Angle2d MINIMUM_POSITION = Angle2d.fromDegrees(27.5);

	public static final Angle2d FORWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(MAXIMUM_POSITION.getDegrees() - 0.1);
	public static final Angle2d BACKWARD_SOFTWARE_LIMIT = Angle2d.fromDegrees(MINIMUM_POSITION.getDegrees() + 0.1);
	public static final double CURRENT_LIMIT = 40;

	public static final double RESET_HOOD_VOLTAGE = -0.6;
	public static final double CURRENT_THRESHOLD_TO_RESET_POSITION = 12;

	public static final double HOOD_LENGTH_METERS = 0.3;
	public static final double MOMENT_OF_INERTIA = 0.001;

	public static Arm createHood() {
		ArmSimulationConstants hoodSimulationConstants = new ArmSimulationConstants(
			MAXIMUM_POSITION,
			MINIMUM_POSITION,
			MINIMUM_POSITION,
			MOMENT_OF_INERTIA,
			HOOD_LENGTH_METERS
		);
		return new TalonFXArmBuilder().withReverseSoftwareLimit(BACKWARD_SOFTWARE_LIMIT)
			.withForwardSoftwareLimit(FORWARD_SOFTWARE_LIMIT)
			.withSlotsConfig(REAL_SLOT, SIMULATION_SLOT)
			.withStatorCurrentLimit(CURRENT_LIMIT)
			.withSupplyCurrentLimit(CURRENT_LIMIT)
			.withFeedbackConfigs(FEEDBACK_CONFIGS)
			.withInverted(IS_INVERTED)
			.withSimulationConstants(hoodSimulationConstants)
			.buildArm(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Hood", IDs.TalonFXIDs.HOOD);
	}

}

