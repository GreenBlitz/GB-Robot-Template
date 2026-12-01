package frc.robot.subsystems.mechanism.builds;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.VelocityPositionArm;
import frc.robot.subsystems.roller.VelocityRoller;

/** Needs gains, which is why these only appear after withSlotsConfig. */
public interface ClosedLoopBuilds {

	VelocityRoller buildVelocityRoller(String logPath);

	Arm buildArm(String logPath);

	VelocityPositionArm buildVelocityPositionArm(String logPath);

}
