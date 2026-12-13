package frc.robot.statemachine;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.RunCommand;

public abstract class StateHandler<T extends Enum<T>> {

  private final String logPath;
  protected Command stateCommand;
  private T currentState;

  public StateHandler(String logPath, T startingState) {
    this.logPath = logPath;
    this.stateCommand = new RunCommand(() -> runByState(getCurrentState()));
    this.currentState = startingState;
    CommandScheduler.getInstance().schedule(stateCommand);
  }

  public String getLogPath() {
    return logPath;
  }

  public T getCurrentState() {
    return currentState;
  }

  public void setState(T state) {
    currentState = state;
  }

  public void log() {
    Logger.recordOutput(getLogPath() + "/currentState", getCurrentState().name());
  }

  public abstract void runByState(T state);
}
