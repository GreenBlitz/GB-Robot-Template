package frc.joysticks;

import edu.wpi.first.wpilibj.DriverStation;

public enum JoystickType {

	XBOX,
	PS5,
	NONE;

	public static JoystickType detect(JoystickPort port) {
		if (!DriverStation.isJoystickConnected(port.getPort())) {
			return NONE;
		}
		if (DriverStation.getJoystickIsXbox(port.getPort())) {
			return XBOX;
		}
		String name = DriverStation.getJoystickName(port.getPort()).toLowerCase();
		if (name.contains("wireless controller") || name.contains("dualsense")) {
			return PS5;
		}
		return NONE;
	}

}
