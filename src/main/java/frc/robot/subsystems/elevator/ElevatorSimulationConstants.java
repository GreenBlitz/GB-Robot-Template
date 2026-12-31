package frc.robot.subsystems.elevator;

import edu.wpi.first.math.system.plant.DCMotor;

public record ElevatorSimulationConstants(
	DCMotor gearbox,
	double gearing,
	double carriageMassKg,
	double drumRadiusMeters,
	double minHeightMeters,
	double maxHeightMeters,
	double startingHeightMeters,
	double momentOfInertiaKgMeterSquared,
	boolean simulateGravity
	) {

}
