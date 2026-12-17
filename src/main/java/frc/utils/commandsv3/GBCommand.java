package frc.utils.commandsv3;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.StagedCommandBuilder;

import java.util.*;
import java.util.function.BooleanSupplier;

public abstract class GBCommand implements Command {

    public static Command none() {
        return Command.noRequirements(coroutine -> {}).named("None");
    }

    public static GBCommand fromCommand(Command command) {
        return new GBCommand()
    }

    private String name;
    private final Set<Mechanism> requirements;

    public GBCommand(String name, Mechanism... requirements) {
        this.name = name;
        this.requirements = Set.of(requirements);
    }

    @Override
    public void run(Coroutine coroutine) {
        initialize();
        while (!isFinished()) {
            execute();
            coroutine.yield();
        }
        onEnd();
    }

    @Override
    public String name() {
        return name;
    }

    @Override
    public Set<Mechanism> requirements() {
        return requirements;
    }

    public void initialize() {}

    public void execute() {}

    public boolean isFinished() { return false; }

    public void onEnd() {}

    public void setName(String name) {
        this.name = name;
    }

    public void addRequirements(Mechanism... mechanisms) {
//        List<Mechanism> newMechanisms = Arrays.stream(mechanisms).toList();
//        newMechanisms.addAll(requirements);
//        return new GBEmptyCommand(
//                name,
//                this::initialize,
//                this::execute,
//                this::isFinished,
//                this::onEnd,
//                newMechanisms.toArray(new Mechanism[0])
//        );
        this.requirements.addAll(Arrays.asList(mechanisms));
    }

}
