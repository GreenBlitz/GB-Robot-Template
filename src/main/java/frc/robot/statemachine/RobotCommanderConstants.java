package frc.robot.statemachine;

import frc.robot.subsystems.swerve.states.SwerveState;

public class RobotCommanderConstants {

  public static class LogPaths {

    public static final String ROBOT_COMMANDER = "robotCommander";
    public static final String SWERVE_STATE_HANDLER = "swerveStateHandler";
  }

  public static class DefaultStates {

    public static final RobotState ROBOT_COMMANDER = null;
    public static final SwerveState SWERVE_STATE_HANDLER = null;
  }
}
