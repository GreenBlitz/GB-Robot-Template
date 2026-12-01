package frc.robot.subsystems.mechanism;

import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.roller.RollerSimulationConstants;

/**
 * Optional settings available on every stage of every controller's builder. Each stage interface extends this with itself as {@code SELF}, so
 * chaining a setting never moves you to a different stage.
 */
public interface CommonMechanismSettings<SELF extends CommonMechanismSettings<SELF>> {

	SELF withInverted();

	SELF withBrake();

	/** TalonFX: supply current limit. SparkMax: smart current limit. Invalid values are ignored with a warning. */
	SELF withCurrentLimit(double currentLimit);

	/** Total reduction from the motor to the mechanism. Invalid values are ignored with a warning. */
	SELF withGearRatio(double gearRatio);

	SELF withSysIdRoutineConfig(SysIdRoutine.Config sysIdRoutineConfig);

	/** Used by roller builds. Without it, no simulation is created. */
	SELF withSimulationConstants(RollerSimulationConstants simulationConstants);

	/** Used by arm builds. Without it, no simulation is created. */
	SELF withSimulationConstants(ArmSimulationConstants simulationConstants);

}
