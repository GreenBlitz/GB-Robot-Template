package frc.robot.subsystems.roller;

import frc.constants.MathConstants;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.interfaces.IRequest;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class VelocityRoller extends Roller {

  private final IRequest<Angle2d> velocityRequest;
  private final VelocityRollerCommandsBuilder commandsBuilder;

  public VelocityRoller(
      String logPath,
      ControllableMotor motor,
      RollerSignals signals,
      IRequest<Double> voltageRequest,
      IRequest<Angle2d> velocityRequest) {
    super(logPath, motor, signals, voltageRequest);
    this.velocityRequest = velocityRequest;
    this.commandsBuilder = new VelocityRollerCommandsBuilder(this);
    setDefaultCommand(commandsBuilder.stop());
  }

  @Override
  public VelocityRollerCommandsBuilder getCommandsBuilder() {
    return commandsBuilder;
  }

  public void setVelocity(Angle2d targetVelocity) {
    motor.applyRequest(velocityRequest.withSetPoint(targetVelocity));
  }

  @Override
  public void stop() {
    super.stop();
    velocityRequest.withSetPoint(MathConstants.ZERO_DEGREES);
  }

  @Override
  public void update() {
    super.update();
    Logger.recordOutput(getLogPath() + "/TargetVelocity", velocityRequest.getSetPoint());
  }
}
