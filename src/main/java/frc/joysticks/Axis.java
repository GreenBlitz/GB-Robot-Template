package frc.joysticks;

import frc.utils.math.ToleranceMath;
import org.wpilib.command2.button.Trigger;

public class Axis {
  private static final double DEFAULT_THRESHOLD_FOR_AXIS_BUTTON = 0.1;

  private final SmartJoystick joystick;
  private final AxisID id;
  private final double deadzone;

  Axis(SmartJoystick joystick, AxisID id, double deadzone) {
    this.joystick = joystick;
    this.id = id;
    this.deadzone = deadzone;
  }

  public double getRawValue() {
    JoystickType type = joystick.getType();
    if (type == JoystickType.NONE) {
      return 0;
    }

    double reading = joystick.getJoystick().getRawAxis(id.getId(type));
    return id.toWantedRange(reading, type);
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
