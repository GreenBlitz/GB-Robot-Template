package frc.utils.commandsv3;

import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;

import java.util.Set;
import java.util.function.BooleanSupplier;

public interface GBCommand implements Command {

    public static final Command none = Command.noRequirements(coroutine -> {}).named("None");

//    public GBCommand(String name, Mechanism... requirements) {
//    }

    @Override
    default void run(Coroutine coroutine) {
        initialize();
        while (!isFinished()) {
            execute();
            coroutine.yield();
        }
        onEnd();
    }

    public void initialize();

    public void execute();

    public boolean isFinished() { return false; }

    public void onEnd() {}
}
