package frc.utils.commandsv3;

import org.wpilib.command3.Mechanism;

import java.util.function.BooleanSupplier;

public class GBEmptyCommand extends GBCommand {

    private Runnable initialize, execute, onEnd;
    private BooleanSupplier isFinished;

    public GBEmptyCommand(
            String name,
            Runnable initialize,
            Runnable execute,
            BooleanSupplier isFinished,
            Runnable onEnd,
            Mechanism... requirements
    ) {
        super(name, requirements);
        this.initialize = initialize;
        this.execute = execute;
        this.isFinished = isFinished;
        this.onEnd = onEnd;
    }

    @Override
    public void initialize() {
        this.initialize.run();
    }

    @Override
    public void execute() {
        this.execute.run();
    }

    @Override
    public boolean isFinished() {
        return this.isFinished.getAsBoolean();
    }

    @Override
    public void onEnd() {
        this.onEnd.run();
    }

}
