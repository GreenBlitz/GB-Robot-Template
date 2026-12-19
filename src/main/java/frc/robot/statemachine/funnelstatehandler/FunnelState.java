package frc.robot.statemachine.funnelstatehandler;


import frc.utils.angle2d.Angle2d;

public enum FunnelState {

	STOP,
	PRE_SHOOT(Angle2d.fromRotations(80), -2.4, -2),
	SHOOT(Angle2d.fromRotations(80), 10.08, 10),
	OUTTAKE(Angle2d.fromRotations(Double.NaN), -9.6, -8),
	ROLL_UNTIL_SENSOR(Angle2d.fromRotations(70), 4.8, 4),
	OUTTAKE_SHOOT(Angle2d.fromRotations(80), -9.6, -8),
	CALIBRATION;

	private final Angle2d magazineVelocity;
	private final double conveyorVoltage;
	private final double upperRollerVoltage;

	FunnelState(Angle2d magazineVelocity, double conveyorVoltage, double upperRollerVoltage) {
		this.magazineVelocity = magazineVelocity;
		this.conveyorVoltage = conveyorVoltage;
		this.upperRollerVoltage = upperRollerVoltage;
	}

	FunnelState() {
		this.magazineVelocity = new Angle2d();
		this.conveyorVoltage = 0;
		this.upperRollerVoltage = 0;
	}

	public Angle2d getMagazineVelocity() {
		return magazineVelocity;
	}

	public double getConveyorVoltage() {
		return conveyorVoltage;
	}

	public double getUpperRollerVoltage() {
		return upperRollerVoltage;
	}

}
