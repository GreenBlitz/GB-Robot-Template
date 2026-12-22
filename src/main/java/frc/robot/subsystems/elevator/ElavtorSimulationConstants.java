package frc.robot.subsystems.elevator;

import edu.wpi.first.math.system.plant.DCMotor;

public record ElavtorSimulationConstants(
        DCMotor gearbox,
        double gearing,
        double carriageMassKg,
        double drumRadiusMeters,
        double minHeightMeters,
        double maxHeightMeters,
        boolean simulateGravity,
        double startingHeightMeters,
        double momentOfInertiaKgMeterSquared,
        double... measurementStdDevs

)
{

}
