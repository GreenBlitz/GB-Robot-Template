package frc.robot.subsystems.mechanism.talonfx;

import frc.robot.subsystems.mechanism.CommonMechanismSettings;
import frc.robot.subsystems.mechanism.builds.ClosedLoopBuilds;
import frc.robot.subsystems.mechanism.builds.MotionMagicBuilds;
import frc.robot.subsystems.mechanism.builds.PlainBuilds;

public interface MotionMagicStage extends
		CommonMechanismSettings<MotionMagicStage>,
		TalonFXSettings<MotionMagicStage>,
		PlainBuilds,
		ClosedLoopBuilds,
		MotionMagicBuilds
{
}

