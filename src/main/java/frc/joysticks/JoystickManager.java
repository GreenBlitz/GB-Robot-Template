package frc.joysticks;

import java.util.ArrayList;
import java.util.HashMap;

public class JoystickManager {

	private static final HashMap<JoystickPort, SmartJoystick> joysticks = new HashMap<>();

	public static void addJoystick(SmartJoystick joystick) {
		joysticks.put(joystick.getPort(), joystick);
	}

	public static SmartJoystick get(JoystickPort port) {
		return joysticks.get(port.getPort());
	}

	public static void redetectAll() {
		for (SmartJoystick joystick : joysticks.values()) {
			joystick.redetect();
		}
	}

}
