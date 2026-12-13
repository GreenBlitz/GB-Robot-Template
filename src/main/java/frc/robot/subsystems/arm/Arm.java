package frc.robot.subsystems.arm;

import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import frc.joysticks.Axis;
import frc.joysticks.SmartJoystick;
import frc.robot.Robot;
import frc.robot.hardware.interfaces.*;
import frc.robot.hardware.phoenix6.request.Phoenix6Request;
import frc.robot.subsystems.GBSubsystem;
import frc.utils.angle2d.Angle2d;
import frc.utils.battery.BatteryUtil;
import frc.utils.calibration.sysid.SysIdCalibrator;
import org.littletonrobotics.junction.Logger;

public class Arm extends GBSubsystem {

  protected final ControllableMotor motor;
  private final ArmSignals signals;
  private final IRequest<Double> voltageRequest;
  private final IRequest<Double> currentRequest;
  private final IFeedForwardRequest positionRequest;
  private final SysIdCalibrator sysIdCalibrator;
  private final double kG;
  private final ArmCommandsBuilder commandsBuilder;

  public Arm(
      String logPath,
      ControllableMotor motor,
      ArmSignals signals,
      IRequest<Double> voltageRequest,
      IRequest<Double> currentRequest,
      IFeedForwardRequest positionRequest,
      double kG) {
    super(logPath);
    this.motor = motor;
    this.signals = signals;
    this.voltageRequest = voltageRequest;
    this.currentRequest = currentRequest;
    this.positionRequest = positionRequest;
    this.kG = kG;
    this.sysIdCalibrator =
        new SysIdCalibrator(
            motor.getSysidConfigInfo(), this, voltage -> setVoltage(voltage + getKgVoltage()));
    commandsBuilder = new ArmCommandsBuilder(this);
    setDefaultCommand(commandsBuilder.stayInPlace());
  }

  public ArmCommandsBuilder getCommandsBuilder() {
    return commandsBuilder;
  }

  public double getVoltage() {
    return signals.voltage().getLatestValue();
  }

  public double getCurrent() {
    return signals.statorCurrent().getLatestValue();
  }

  public Angle2d getVelocity() {
    return signals.velocity().getLatestValue();
  }

  public Angle2d getPosition() {
    return signals.position().getLatestValue();
  }

  public void setCurrent(double current) {
    Logger.recordOutput(getLogPath() + "/TargetCurrent", current);
    motor.applyRequest(currentRequest.withSetPoint(current));
  }

  public void setCurrentWithoutLimit(double current) {
    if (currentRequest instanceof Phoenix6Request<Double> phoenix6CurrentRequest) {
      if (phoenix6CurrentRequest.getControlRequest()
          instanceof TorqueCurrentFOC torqueCurrentRequest) {
        torqueCurrentRequest.IgnoreSoftwareLimits = true;
        setCurrent(current);
        torqueCurrentRequest.IgnoreSoftwareLimits = false;
      }
    }
  }

  public SysIdCalibrator getSysIdCalibrator() {
    return sysIdCalibrator;
  }

  public boolean isAtPosition(Angle2d targetPosition, Angle2d tolerance) {
    return signals.position().isNear(targetPosition, tolerance);
  }

  public boolean isPastPosition(Angle2d position) {
    return signals.position().isGreater(position);
  }

  public boolean isBehindPosition(Angle2d position) {
    return signals.position().isLess(position);
  }

  public void update() {
    motor.updateSimulation();
    updateInputs();
    log();
  }

  private void updateInputs() {
    motor.updateInputs(
        signals.voltage(),
        signals.statorCurrent(),
        signals.torqueCurrent(),
        signals.velocity(),
        signals.position());
  }

  public void log() {
    Logger.recordOutput(getLogPath() + "/PositionTarget", positionRequest.getSetPoint());
    Logger.recordOutput(
        getLogPath() + "/ArbitraryFeedForward", positionRequest.getArbitraryFeedForward());
  }

  public void setVoltage(double voltage) {
    motor.applyRequest(voltageRequest.withSetPoint(voltage));
  }

  public void setBrake(boolean brake) {
    motor.setBrake(brake);
  }

  public void setTargetPosition(Angle2d targetPosition) {
    motor.applyRequest(positionRequest.withSetPoint(targetPosition));
  }

  public void setPosition(Angle2d targetPosition) {
    motor.resetPosition(targetPosition);
  }

  public void setPower(double power) {
    motor.setPower(power);
  }

  public void setFeedForward(double arbitraryFeedForward) {
    positionRequest.withArbitraryFeedForward(arbitraryFeedForward);
  }

  public void stayInPlace() {
    setTargetPosition(signals.position().getLatestValue());
  }

  public double getKgVoltage() {
    return Robot.ROBOT_TYPE.isReal() ? kG * getPosition().getCos() : 0;
  }

  public void applyCalibrationBindings(SmartJoystick joystick, double maxCalibrationPower) {
    // Calibrate kG using phoenix tuner by setting the voltage

    // Check limits
    joystick.R1.whileTrue(
        commandsBuilder.setPower(() ->
            joystick.getAxisValue(Axis.LEFT_Y) * maxCalibrationPower
                + (getKgVoltage() / BatteryUtil.getCurrentVoltage())));

    // Calibrate feed forward using sys id:
    sysIdCalibrator.setAllButtonsForCalibration(joystick);
  }

  public void setVoltageWithoutLimit(double voltage) {
    if (voltageRequest instanceof Phoenix6Request<Double> phoenix6VoltageRequest) {
      if (phoenix6VoltageRequest.getControlRequest() instanceof VoltageOut voltageOutRequest) {
        voltageOutRequest.IgnoreSoftwareLimits = true;
        voltageRequest.withSetPoint(voltage);
        motor.applyRequest(voltageRequest);
        voltageOutRequest.IgnoreSoftwareLimits = false;
      }
    }
  }
}
