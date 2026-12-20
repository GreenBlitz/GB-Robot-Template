package frc.joysticks;

import frc.constants.MathConstants;
import frc.robot.Robot;
import frc.utils.alerts.Alert;
import frc.utils.alerts.AlertManager;
import frc.utils.alerts.PeriodicAlert;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.button.Trigger;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.Joystick;
import org.wpilib.system.Timer;

public class SmartJoystick {

  private static final double DEADZONE = 0.07;
  private static final double REDETECT_JOYSTICK_TYPE_PERIOD_SECONDS = 0.2;

  public final Trigger A, B, X, Y, L1, R1, START, BACK, L3, R3;
  public final Trigger POV_UP, POV_RIGHT, POV_DOWN, POV_LEFT;
  public final Axis LEFT_X, LEFT_Y, LEFT_TRIGGER, RIGHT_TRIGGER, RIGHT_X, RIGHT_Y;
  private final Joystick joystick;
  private final JoystickPort port;
  private final String logPath;

  private JoystickType type = JoystickType.NONE;
  private double lastDetectTime = Double.NEGATIVE_INFINITY;

  public SmartJoystick(JoystickPort joystickPort) {
    this(joystickPort, DEADZONE, false);
  }

  public SmartJoystick(JoystickPort joystickPort, double deadzone) {
    this(joystickPort, deadzone, false);
  }

  public SmartJoystick(JoystickPort joystickPort, boolean alertOnDisconnect) {
    this(joystickPort, DEADZONE, alertOnDisconnect);
  }

  public SmartJoystick(JoystickPort joystickPort, double deadzone, boolean alertOnDisconnect) {
    this.port = joystickPort;
    this.joystick = new Joystick(port.getPort());
    this.logPath = "Joysticks/" + port;

    this.A = button(ButtonID.A_CROSS);
    this.B = button(ButtonID.B_CIRCLE);
    this.X = button(ButtonID.X_SQUARE);
    this.Y = button(ButtonID.Y_TRIANGLE);
    this.L1 = button(ButtonID.L1);
    this.R1 = button(ButtonID.R1);
    this.BACK = button(ButtonID.BACK_SHARE);
    this.START = button(ButtonID.START_OPTIONS);
    this.L3 = button(ButtonID.L3);
    this.R3 = button(ButtonID.R3);

    this.POV_UP = pov(MathConstants.ZERO_DEGREES);
    this.POV_RIGHT = pov(MathConstants.COUNTER_CLOCKWISE_90DEG);
    this.POV_DOWN = pov(MathConstants.COUNTER_CLOCKWISE_180DEG);
    this.POV_LEFT = pov(Angle2d.fromDegrees(270));

    this.LEFT_X = new Axis(this, AxisID.LEFT_X, deadzone);
    this.LEFT_Y = new Axis(this, AxisID.LEFT_Y, deadzone);
    this.RIGHT_X = new Axis(this, AxisID.RIGHT_X, deadzone);
    this.RIGHT_Y = new Axis(this, AxisID.RIGHT_Y, deadzone);
    this.LEFT_TRIGGER = new Axis(this, AxisID.LEFT_TRIGGER, deadzone);
    this.RIGHT_TRIGGER = new Axis(this, AxisID.RIGHT_TRIGGER, deadzone);

    if (Robot.ROBOT_TYPE.isReal() && alertOnDisconnect) {
      AlertManager.addAlert(
          new PeriodicAlert(
              Alert.AlertType.ERROR, logPath + "/Isn't usable at", () -> !isUsable(), true));
    }
    JoystickManager.addJoystick(this);
  }

  private Trigger button(ButtonID map) {
    return new Trigger(
        () -> getType() != JoystickType.NONE && joystick.getRawButton(map.getId(getType())));
  }

  private Trigger pov(Angle2d angle) {
    return new Trigger(() ->
        getType() != JoystickType.NONE
            && joystick.getPOV().getAngle().get().getDegrees() == angle.getDegrees());
  }

  public JoystickType getType() {
    return type;
  }

  public void redetect() {
    double now = Timer.getTimestamp();
    if (now - lastDetectTime >= REDETECT_JOYSTICK_TYPE_PERIOD_SECONDS) {
      type = JoystickType.detect(port);
      lastDetectTime = now;
    }
    Logger.recordOutput(getLogPath(), type);
  }

  public JoystickPort getPort() {
    return port;
  }

  GenericHID getJoystick() {
    return joystick.getHID();
  }

  public String getLogPath() {
    return logPath;
  }

  public boolean isUsable() {
    return joystick.getHID().isConnected() && type != JoystickType.NONE;
  }

  public void setRumble(GenericHID.RumbleType side, double power) {
    joystick.getHID().setRumble(side, power);
  }

  public void stopRumble(GenericHID.RumbleType side) {

    setRumble(side, 0);
  }
}
