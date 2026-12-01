package frc.robot.subsystems.mechanism;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.hardware.simulations.MechanismSimulation;
import frc.robot.hardware.simulations.wpilib.FlywheelSimulation;
import frc.robot.hardware.simulations.wpilib.SimpleMotorSimulation;
import frc.robot.hardware.simulations.wpilib.SingleJointedArmSimulation;
import frc.robot.subsystems.arm.ArmSimulationConstants;
import frc.robot.subsystems.roller.RollerSimulationConstants;
import org.littletonrobotics.junction.Logger;

/**
 * The settings every controller understands. One instance backs all the stage views of a single builder, the same way the fields of
 * StagedCommandBuilder back its stage views. Controller builders read it when they build and translate it into their own configuration.
 */
public final class MechanismState {

	public boolean inverted = false;
	public boolean brake = false;
	public Double currentLimit = null;
	public double gearRatio = 1;
	public SysIdRoutine.Config sysIdRoutineConfig = new SysIdRoutine.Config();
	public RollerSimulationConstants rollerSimulationConstants = null;
	public ArmSimulationConstants armSimulationConstants = null;

	public MechanismSimulation buildRollerSimulation(DCMotor gearbox, double gearing) {
		if (rollerSimulationConstants == null) {
			return null;
		}
		double momentOfInertia = rollerSimulationConstants.momentOfInertiaKgMeterSquared();

		return switch (rollerSimulationConstants.rollerType()) {
			case FLYWHEEL ->
				new FlywheelSimulation(new FlywheelSim(LinearSystemId.createFlywheelSystem(gearbox, momentOfInertia, gearing), gearbox));
			case MOTOR ->
				new SimpleMotorSimulation(new DCMotorSim(LinearSystemId.createDCMotorSystem(gearbox, momentOfInertia, gearing), gearbox));
		};
	}

	public MechanismSimulation buildArmSimulation(DCMotor gearbox, double gearing) {
		if (armSimulationConstants == null) {
			return null;
		}
		return new SingleJointedArmSimulation(
			new SingleJointedArmSim(
				LinearSystemId.createDCMotorSystem(gearbox, armSimulationConstants.momentOfInertiaKgMeterSquared(), gearing),
				gearbox,
				gearing,
				armSimulationConstants.armLengthMeters(),
				armSimulationConstants.minPosition().getRadians(),
				armSimulationConstants.maxPosition().getRadians(),
				false,
				armSimulationConstants.startingPosition().getRadians()
			),
			gearing
		);
	}

	public static void warn(String message) {
		Logger.recordOutput("[MechanismBuilder] " + message, false);
	}

}
