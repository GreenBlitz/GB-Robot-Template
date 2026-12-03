package frc.robot.statemachine.stateHandlers;

import frc.robot.subsystems.SubsystemCommandsBuilder;

public abstract class SubsystemStateHandler<T> extends StateHandler<T> {

  private final SubsystemCommandsBuilder commandsBuilder;

  public SubsystemStateHandler(String logPath, T defaultState, SubsystemCommandsBuilder commandsBuilder) {
    super(logPath, defaultState);
    this.commandsBuilder = commandsBuilder;
  }
}
