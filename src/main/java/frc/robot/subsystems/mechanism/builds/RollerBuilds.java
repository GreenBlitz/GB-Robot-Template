package frc.robot.subsystems.mechanism.builds;

import frc.robot.subsystems.roller.Roller;

/** Builds that need no closed-loop gains, so they are available on every stage of every controller. */
public interface RollerBuilds {

	Roller buildRoller(String logPath);

}
