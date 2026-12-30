package frc.robot.subsystems.elevator;

public record ElevatorConstants(
		double minimumHeightMeters,
		double cruiseVelocityMetersPerSecond,
		double accelerationMetersPerSecondSquared,
		double drumHeightMeters,
		double drumRadiusMeters
) {
	public ElevatorConstants(){
		this(0.0, 0.0, 0.0, 0.0, 0.0);
	}
}
