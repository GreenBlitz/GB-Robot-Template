package frc.joysticks;

public enum AxisID {

	LEFT_X(0, 0, true),
	LEFT_Y(1, 1, true),
	RIGHT_X(4, 2, true),
	RIGHT_Y(5, 5, true),
	LEFT_TRIGGER(2, 3, false),
	RIGHT_TRIGGER(3, 4, false);

	private final int xboxId, ps5Id;
	private final boolean inverted;

	AxisID(int xboxId, int ps5Id, boolean inverted) {
		this.xboxId = xboxId;
		this.ps5Id = ps5Id;
		this.inverted = inverted;
	}

	public int getId(JoystickType type) {
		return type == JoystickType.PS5 ? ps5Id : xboxId;
	}

	public boolean isInverted() {
		return inverted;
	}

}
