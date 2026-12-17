package frc.joysticks;

import static frc.joysticks.AxisRange.SIGNED;
import static frc.joysticks.AxisRange.UNSIGNED;

import java.util.EnumMap;
import java.util.Map;

/**
 * Describes one logical axis: which port and value range each controller type reports it with,
 * which range the robot code wants to receive, and whether it is inverted. Supporting a new
 * controller means adding an entry per axis here. Nothing else changes.
 */
public enum AxisID {
  LEFT_X(SIGNED, xbox(0, SIGNED, true), ps5(0, SIGNED, true)),
  LEFT_Y(SIGNED, xbox(1, SIGNED, true), ps5(1, SIGNED, true)),
  RIGHT_X(SIGNED, xbox(4, SIGNED, true), ps5(2, SIGNED, true)),
  RIGHT_Y(SIGNED, xbox(5, SIGNED, true), ps5(5, SIGNED, true)),
  LEFT_TRIGGER(UNSIGNED, xbox(2, UNSIGNED, false), ps5(3, SIGNED, false)),
  RIGHT_TRIGGER(UNSIGNED, xbox(3, UNSIGNED, false), ps5(4, SIGNED, false));

  private static final JoystickType FALLBACK_TYPE = JoystickType.XBOX;

  private record JoystickAxis(JoystickType type, int port, AxisRange range, boolean inverted) {}

  private final AxisRange wantedRange;
  private final Map<JoystickType, JoystickAxis> bindings = new EnumMap<>(JoystickType.class);

  AxisID(AxisRange wantedRange, JoystickAxis... joystickAxes) {
    this.wantedRange = wantedRange;
    for (JoystickAxis joystickAxis : joystickAxes) {
      this.bindings.put(joystickAxis.type(), joystickAxis);
    }
  }

  private static JoystickAxis xbox(int port, AxisRange range, boolean inverted) {
    return new JoystickAxis(JoystickType.XBOX, port, range, inverted);
  }

  private static JoystickAxis ps5(int port, AxisRange range, boolean inverted) {
    return new JoystickAxis(JoystickType.PS5, port, range, inverted);
  }

  public int getId(JoystickType type) {
    return bindingFor(type).port();
  }

  public double toWantedRange(double rawValue, JoystickType type) {
    double value = bindingFor(type).range().convertTo(wantedRange, rawValue);
    return bindingFor(type).inverted ? wantedRange.invert(value) : value;
  }

  private JoystickAxis bindingFor(JoystickType type) {
    return bindings.getOrDefault(type, bindings.get(FALLBACK_TYPE));
  }
}
