package frc.controllers.joysticks;

import edu.wpi.first.wpilibj.DriverStation;

public enum JoystickType {

	XBOX,
	PS5,
	NONE;

	public static JoystickType detect(JoystickPort port) {
		String name = DriverStation.getJoystickName(port.getPort()).toLowerCase();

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
