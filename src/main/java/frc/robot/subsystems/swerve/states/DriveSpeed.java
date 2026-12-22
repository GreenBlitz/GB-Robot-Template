package frc.robot.subsystems.swerve.states;

public enum DriveSpeed {

	DEFAULT(1, 0.8),
	SHOOT(0.2, 0.8),
	PASS(0.5, 0.8),
	BOOST_SHOOT(0.5, 0.8),
	BOOST_PASS(0.7, 0.8),
	SLOW(0.4, 0.4);

	private final double translationSpeedFactor;
	private final double rotationSpeedFactor;

	DriveSpeed(double translationSpeedFactor, double rotationSpeedFactor) {
		this.translationSpeedFactor = translationSpeedFactor;
		this.rotationSpeedFactor = rotationSpeedFactor;
	}

	public double getTranslationSpeedFactor() {
		return translationSpeedFactor;
	}

	public double getRotationSpeedFactor() {
		return rotationSpeedFactor;
	}

}
