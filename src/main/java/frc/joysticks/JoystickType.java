package frc.joysticks;

import edu.wpi.first.wpilibj.DriverStation;

public enum JoystickType {

	XBOX,
	PS5,
	NONE;

	public static JoystickType detect(int port) {
		if (!DriverStation.isJoystickConnected(port)) {
			return NONE;
		}
		if (DriverStation.getJoystickIsXbox(port)) {
			return XBOX;
		}
		String name = DriverStation.getJoystickName(port).toLowerCase();
		if (name.contains("wireless controller") || name.contains("dualsense")) {
			return PS5;
		}
		return NONE; // unsupported: don't throw during a match, just ignore it
	}

}
