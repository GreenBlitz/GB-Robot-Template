package frc.robot.subsystems.mechanism.talonfx;

import com.ctre.phoenix6.configs.Slot0Configs;
import frc.robot.subsystems.mechanism.CommonMechanismSettings;
import frc.robot.subsystems.mechanism.builds.PlainBuilds;

public interface NeedsGainsStage extends CommonMechanismSettings<NeedsGainsStage>, TalonFXSettings<NeedsGainsStage>, PlainBuilds {

	/** Chooses the real or simulation gains depending on the robot type. */
	NeedsMotionMagicStage withSlotsConfig(Slot0Configs realSlotsConfig, Slot0Configs simulationSlotsConfig);

}

