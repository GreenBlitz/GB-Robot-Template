package frc.robot.subsystems.roller;

public record RollerSimulationConstants(
    double momentOfInertiaKgMeterSquared, RollerType rollerType) {

  public enum RollerType {
    FLYWHEEL,
    SIMPLE
  }
}
