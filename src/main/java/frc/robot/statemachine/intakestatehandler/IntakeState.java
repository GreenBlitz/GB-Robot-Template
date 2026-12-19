package frc.robot.statemachine.intakestatehandler;

import frc.utils.angle2d.Angle2d;

public enum IntakeState {

	CLOSED(Angle2d.fromDegrees(97), 0.3),
	SLOW_CLOSE(Angle2d.fromDegrees(Double.NaN), 0.3),
	INTAKE(Angle2d.fromDegrees(32), 0.9),
	OUTTAKE(Angle2d.fromDegrees(32), -0.9),
	RESET_PIVOT(Angle2d.fromRotations(Double.NaN), Double.NaN),
	CALIBRATION(Angle2d.fromRotations(Double.NaN), Double.NaN),
	STAY_IN_PLACE(Angle2d.fromRotations(Double.NaN), Double.NaN);

	private final Angle2d pivotPosition;
	private final double intakePower;

	IntakeState(Angle2d pivotPosition, double intakePower) {
		this.pivotPosition = pivotPosition;
		this.intakePower = intakePower;
	}

	public Angle2d getPivotPosition() {
		return pivotPosition;
	}

	public double getIntakePower() {
		return intakePower;
	}

}
