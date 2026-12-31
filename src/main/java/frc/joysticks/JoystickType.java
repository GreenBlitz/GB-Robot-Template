package frc.joysticks;

import org.wpilib.driverstation.DriverStation;

public enum JoystickType {

	XBOX,
	PS5,
	NONE;

	public static JoystickType detect(JoystickPort port) {
		String name = DriverStation.getGenericHID(port.getPort()).getName().toLowerCase();

		if (name.isEmpty()) {
			return NONE;
		}
		if (name.contains("xbox") || name.contains("keyboard")) {
			return XBOX;
		}
		if (name.contains("dualsense")) {
			return PS5;
		}
		return NONE;
	}

}
