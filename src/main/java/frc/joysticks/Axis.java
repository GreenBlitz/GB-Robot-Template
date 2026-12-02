package frc.joysticks;

import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.utils.math.ToleranceMath;

public class Axis {

	private static final double DEFAULT_THRESHOLD_FOR_AXIS_BUTTON = 0.1;

	private final SmartJoystick joystick;
	private final AxisID map;
	private final double deadzone;

	Axis(SmartJoystick joystick, AxisID map, double deadzone) {
		this.joystick = joystick;
		this.map = map;
		this.deadzone = deadzone;
	}

	public double getRawValue() {
		JoystickType type = joystick.getType();
		if (type == JoystickType.NONE) {
			return 0;
		}
		double value = joystick.getJoystick().getRawAxis(map.getId(type));
		return map.isInverted() ? -value : value;
	}

	public double getValue() {
		return ToleranceMath.applyDeadband(getRawValue(), deadzone);
	}

	public Trigger getAsButton(double threshold) {
		return new Trigger(() -> Math.abs(getValue()) > threshold);
	}

	public Trigger getAsButton() {
		return getAsButton(DEFAULT_THRESHOLD_FOR_AXIS_BUTTON);
	}

}
