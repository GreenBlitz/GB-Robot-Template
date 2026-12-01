package frc.robot.subsystems.mechanism.talonfx;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.mechanism.CommonMechanismSettings;
import frc.robot.subsystems.mechanism.builds.ClosedLoopBuilds;
import frc.robot.subsystems.mechanism.builds.PlainBuilds;

public interface NeedsMotionMagicStage
	extends
		CommonMechanismSettings<NeedsMotionMagicStage>,
		TalonFXSettings<NeedsMotionMagicStage>,
		PlainBuilds,
		ClosedLoopBuilds
{

	/** Invalid values are raised to a small positive minimum with a warning, since 0 would silently disable the profile. */
	MotionMagicStage withMotionMagic(Rotation2d maxVelocityRPS, Rotation2d maxAccelerationRPSSquare);

}
