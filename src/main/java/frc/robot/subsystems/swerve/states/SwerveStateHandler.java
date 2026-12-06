package frc.robot.subsystems.swerve.states;

import frc.robot.statemachine.StateHandler;
import frc.robot.subsystems.swerve.SwerveCommandsBuilder;

public class SwerveStateHandler extends StateHandler<SwerveState> {

  private final SwerveCommandsBuilder swerveCommandsBuilder;

  public SwerveStateHandler(
      String logPath, SwerveState defaultState, SwerveCommandsBuilder swerveCommandsBuilder) {
    super(logPath, defaultState);
    this.swerveCommandsBuilder = swerveCommandsBuilder;
  }

  @Override
  public void runByState(SwerveState state) {}
}
