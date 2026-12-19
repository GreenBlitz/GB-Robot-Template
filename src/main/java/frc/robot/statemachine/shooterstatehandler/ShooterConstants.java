package frc.robot.statemachine.shooterstatehandler;

import frc.utils.angle2d.Angle2d;
import frc.utils.LoggedNetworkAngle2d;

public class ShooterConstants {

	public static final Angle2d DEFAULT_FLYWHEEL_ROTATIONS_PER_SECOND = Angle2d.fromRotations(10);

	public static final LoggedNetworkAngle2d turretCalibrationAngle = new LoggedNetworkAngle2d("Tunable/TurretAngle", Angle2d.fromDegrees(0.0));
	public static final LoggedNetworkAngle2d hoodCalibrationAngle = new LoggedNetworkAngle2d("Tunable/HoodAngle", Angle2d.fromDegrees(0.0));
	public static final LoggedNetworkAngle2d flywheelCalibrationRotations = new LoggedNetworkAngle2d(
		"Tunable/FlywheelRotations",
		Angle2d.fromRotations(0.0)
	);

}
