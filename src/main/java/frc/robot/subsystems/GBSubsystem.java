package frc.robot.subsystems;

import frc.utils.commandsv3.GBCommand;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.*;

public abstract class GBSubsystem implements Mechanism {

  private final String logPath;
  private Command currentCommand;
  private boolean isRunningIndependently;

  public GBSubsystem(String logPath) {
    this.logPath = logPath;
    this.currentCommand = GBCommand.none();
  }

  public Command getCurrentCommand() {
    return currentCommand;
  }

  public String getLogPath() {
    return logPath;
  }

  public boolean isRunningIndependently() {
    return isRunningIndependently;
  }

  public void setIsRunningIndependently(boolean isRunningIndependently) {
    this.isRunningIndependently = isRunningIndependently;
  }

  public final void periodic() {
    Logger.recordOutput(getLogPath() + "/CurrentCommand", getCurrentCommand().name());
    Logger.recordOutput(getLogPath() + "/IsRunningIndependently", isRunningIndependently());
    subsystemPeriodic();
  }

  protected void subsystemPeriodic() {}

  public GBCommand asSubsystemCommand(GBCommand command, String commandName) {
    command.setName(commandName);
    command.addRequirements(this);
//    return command.beforeStarting(new InstantCommand(() -> currentCommand = command));
    return Command.noRequirements(coroutine -> currentCommand = command).named("Change Current Command").andThen(command).named("A");
  }
}
