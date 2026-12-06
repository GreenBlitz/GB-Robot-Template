package frc.robot.statemachine;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.RunCommand;

public abstract class StateHandler<T extends State> {

  private final String logPath;
  protected Command stateCommand;
  private T currentState;

  public StateHandler(String logPath, T startingState) {
    this.logPath = logPath;
    this.stateCommand = new RunCommand(() -> runByState(getCurrentState()));
    this.currentState = startingState;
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
    Logger.recordOutput(getLogPath() + "/currentState", getCurrentState().getName());
  }

  public abstract void runByState(T state);
}
