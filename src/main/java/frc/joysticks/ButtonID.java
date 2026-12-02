package frc.joysticks;

public enum ButtonID {

	A(1, 2),
	B(2, 3),
	X(3, 1),
	Y(4, 4),
	L1(5, 5),
	R1(6, 6),
	BACK(7, 9),
	START(8, 10),
	L3(9, 11),
	R3(10, 12);

	private final int xboxId, ps5Id;

	ButtonID(int xboxId, int ps5Id) {
		this.xboxId = xboxId;
		this.ps5Id = ps5Id;
	}

	public int getId(JoystickType type) {
		return switch (type) {
			case XBOX -> xboxId;
			case PS5 -> ps5Id;
			case NONE -> -1;
		};
	}

}
