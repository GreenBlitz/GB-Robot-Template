package frc.robot.statemachine;

import frc.robot.Robot;

public class RobotCommander extends StateHandler<RobotState> {

  //  swerve and other StateHandlers

  public RobotCommander(String logPath, RobotState startingState, Robot robot) {
    super(logPath, startingState);
  }

  @Override
  public void runByState(RobotState state) {
    switch (state) {
      default -> {}
    }
  }
}
