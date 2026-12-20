package frc.joysticks;

public enum JoystickPort {
  MAIN(0),
  SECOND(1),
  THIRD(2),
  FOURTH(3),
  FIFTH(4),
  SIXTH(5);

  private final int port;

  JoystickPort(int port) {
    this.port = port;
  }

  public int getPort() {
    return port;
  }
}
