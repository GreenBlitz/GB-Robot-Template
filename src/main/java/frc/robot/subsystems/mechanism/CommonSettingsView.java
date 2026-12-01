package frc.robot.subsystems.mechanism;

import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.roller.RollerSimulationConstants;

/**
 * Implements the common settings once, on top of the shared {@link MechanismState}. Every concrete stage view extends this and adds only what is
 * specific to its stage.
 */
public abstract class CommonSettingsView<SELF extends CommonMechanismSettings<SELF>> implements CommonMechanismSettings<SELF> {

	protected final MechanismState state;

	protected CommonSettingsView(MechanismState state) {
		this.state = state;
	}

	@SuppressWarnings("unchecked")
	protected final SELF self() {
		return (SELF) this;
	}

	@Override
	public SELF withInverted() {
		state.inverted = true;
		return self();
	}

	@Override
	public SELF withBrake() {
		state.brake = true;
		return self();
	}

	@Override
	public SELF withCurrentLimit(double currentLimit) {
		if (currentLimit > 0) {
			state.currentLimit = currentLimit;
		} else {
			MechanismState.warn("Ignoring invalid current limit (" + currentLimit + ")");
		}
		return self();
	}

	@Override
	public SELF withGearRatio(double gearRatio) {
		if (gearRatio > 0) {
			state.gearRatio = gearRatio;
		} else {
			MechanismState.warn("Ignoring invalid gear ratio (" + gearRatio + "), keeping " + state.gearRatio);
		}
		return self();
	}

	@Override
	public SELF withSysIdRoutineConfig(SysIdRoutine.Config sysIdRoutineConfig) {
		if (sysIdRoutineConfig != null) {
			state.sysIdRoutineConfig = sysIdRoutineConfig;
		}
		return self();
	}

	@Override
	public SELF withSimulationConstants(RollerSimulationConstants simulationConstants) {
		state.rollerSimulationConstants = simulationConstants;
		return self();
	}

	@Override
	public SELF withSimulationConstants(ArmSimulationConstants simulationConstants) {
		state.armSimulationConstants = simulationConstants;
		return self();
	}

}
