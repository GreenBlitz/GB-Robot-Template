package frc.robot.subsystems.roller;

import frc.constants.MathConstants;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IRequest;
import frc.robot.subsystems.GBSubsystem;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class Roller extends GBSubsystem {

  protected final ControllableMotor motor;
  private final RollerSignals signals;
  private final IRequest<Double> voltageRequest;
  private final RollerCommandsBuilder commandsBuilder;
  private Angle2d targetPosition;

  public Roller(
      String logPath,
      ControllableMotor motor,
      RollerSignals signals,
      IRequest<Double> voltageRequest) {
    super(logPath);
    this.motor = motor;
    this.signals = signals;
    this.voltageRequest = voltageRequest;
    this.commandsBuilder = new RollerCommandsBuilder(this);
    this.motor.resetPosition(Angle2d.fromRotations(0));

    this.targetPosition = MathConstants.ZERO_DEGREES;
    motor.resetPosition(targetPosition);
    setDefaultCommand(commandsBuilder.stop());
  }

  public RollerCommandsBuilder getCommandsBuilder() {
    return commandsBuilder;
  }

  public void updateTargetPosition(Angle2d targetPosition) {
    this.targetPosition = targetPosition;
  }

  public void setVoltage(double voltage) {
    motor.applyRequest(voltageRequest.withSetPoint(voltage));
  }

  public void setPower(double power) {
    motor.setPower(power);
  }

  public void stop() {
    motor.stop();
  }

  public void setBrake(boolean brake) {
    motor.setBrake(brake);
  }

  public double getVoltage() {
    return signals.voltage().getLatestValue();
  }

  public double getCurrent() {
    return signals.statorCurrent().getLatestValue();
  }

  public Angle2d getPosition() {
    return signals.position().getLatestValue();
  }

  public Angle2d getVelocity() {
    return signals.velocity().getLatestValue();
  }

  public boolean isAtPosition(Angle2d position, Angle2d tolerance) {
    return signals.position().isNear(position, tolerance);
  }

  public boolean isBehindPosition(Angle2d position) {
    return signals.position().isLess(position);
  }

  public boolean isPastPosition(Angle2d position) {
    return signals.position().isGreater(position);
  }

  public boolean isPastTargetPosition() {
    return isPastPosition(targetPosition);
  }

  public boolean isBehindTargetPosition() {
    return isBehindPosition(targetPosition);
  }

  public void update() {
    motor.updateSimulation();
    motor.updateInputs(
        signals.voltage(), signals.statorCurrent(), signals.position(), signals.velocity());
    Logger.recordOutput(getLogPath() + "/PositionTarget", targetPosition);
  }
}
