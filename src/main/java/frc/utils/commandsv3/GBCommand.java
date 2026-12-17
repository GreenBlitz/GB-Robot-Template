package frc.utils.commandsv3;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

import java.util.Set;
import java.util.function.BooleanSupplier;

public class GBCommand implements Command {

    public static final Command none = Command.noRequirements(coroutine -> {}).named("None");

    private final Runnable initialize;
    private final Runnable execute;
    private final BooleanSupplier isFinished;
    private final Runnable onEnd;
    private final String name;
    private final Set<Mechanism> requirements;

    public GBCommand(Runnable initialize, Runnable execute, BooleanSupplier isFinished, Runnable onEnd, String name, Mechanism... requirements) {
        this.initialize = initialize;
        this.execute = execute;
        this.isFinished = isFinished;
        this.onEnd = onEnd;
        this.name = name;
        this.requirements = Set.of(requirements);
    }

    @Override
    public void run(Coroutine coroutine) {
        initialize.run();
        while (!isFinished.getAsBoolean()) {
            execute.run();
            coroutine.yield();
        }
        onEnd.run();
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public Set<Mechanism> requirements() {
        return requirements;
    }
}
