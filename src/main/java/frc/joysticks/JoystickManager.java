package frc.joysticks;

import java.util.ArrayList;

public class JoystickManager {

	private static final ArrayList<SmartJoystick> joysticks = new ArrayList<>();

	public static void addJoystick(SmartJoystick joystick) {
		joysticks.add(joystick);
	}

	public static SmartJoystick get(JoystickPort port) {
		return joysticks.get(port.getPort());
	}

	public static void redetectAll() {
		for (SmartJoystick joystick : joysticks) {
			joystick.redetect();
		}
	}

}
