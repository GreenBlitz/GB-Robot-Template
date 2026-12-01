package frc.robot.subsystems.mechanism.builds;

import frc.robot.subsystems.roller.VelocityRoller;

public interface PlainBuilds extends RollerBuilds {

	VelocityRoller buildBangBangVelocityRoller(String logPath, double maxForwardPower, double maxBackwardPower);

}
