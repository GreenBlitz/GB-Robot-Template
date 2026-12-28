package frc.robot.subsystems.elevator;

public record ElevatorConstants(
		double MINIMUM_HEIGHT_METERS,
		double CRUISE_VELOCITY_METERS_PER_SECOND,
		double ACCELERATION_METERS_PER_SECOND_SQUARED,
		double DRUM_DIAMETER_METERS,
		double DRUM_RADIUS_METERS
) {
	// No-arg constructor with your default values
	public ElevatorConstants() {
		this(0.0, 0.0, 0.0, 0.2, 0.0);
	}
}
