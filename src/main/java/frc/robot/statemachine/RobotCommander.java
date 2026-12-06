package frc.robot.statemachine;

import frc.robot.Robot;

public class RobotCommander extends StateHandler<RobotState> {

  //  other StateHandlers

  public RobotCommander(String logPath, RobotState defaultState, Robot robot) {
    super(logPath, defaultState);
  }

  @Override
  public void runByState(RobotState state) {
    switch (state) {
      default -> {}
    }
  }
}
