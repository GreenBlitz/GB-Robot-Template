package frc.robot.statemachine;

import frc.robot.Robot;
import frc.robot.subsystems.swerve.states.SwerveStateHandler;

public class RobotCommander extends StateHandler<RobotState> {

  private final SwerveStateHandler swerveStateHandler;

  //  other StateHandlers

  public RobotCommander(String logPath, RobotState startingState, Robot robot) {
    super(logPath, startingState);
    this.swerveStateHandler =
        new SwerveStateHandler(
            StateMachineConstants.LogPaths.SWERVE_STATE_HANDLER,
            StateMachineConstants.DefaultStates.SWERVE_STATE_HANDLER,
            robot.getSwerve().getCommandsBuilder());
  }

  @Override
  public void runByState(RobotState state) {
    switch (state) {
      default -> {}
    }
  }
}
