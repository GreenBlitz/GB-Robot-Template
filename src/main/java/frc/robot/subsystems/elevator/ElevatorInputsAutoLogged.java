package frc.robot.subsystems.elevator;

import java.lang.Cloneable;
import java.lang.Override;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class ElevatorInputsAutoLogged extends ElevatorInputs implements LoggableInputs, Cloneable {
    @Override
    public void toLog(LogTable table) {
        table.put("Data", data);
    }

    @Override
    public void fromLog(LogTable table) {
        data = table.get("Data", data);
    }

    public ElevatorInputsAutoLogged clone() {
        ElevatorInputsAutoLogged copy = new ElevatorInputsAutoLogged();
        copy.data = this.data;
        return copy;
    }
}
