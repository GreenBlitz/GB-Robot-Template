package frc.robot.subsystems.mechanism.builds;

import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.DynamicMotionMagicArm;

/** Needs motion magic constants, which is why these only appear after withMotionMagic. */
public interface MotionMagicBuilds {

	Arm buildMotionMagicArm(String logPath);

	DynamicMotionMagicArm buildDynamicArm(String logPath);

}
