package frc.utils.battery;

import frc.constants.IPs;
import frc.robot.Robot;
import frc.utils.CMDHandler;
import frc.utils.alerts.Alert;
import frc.utils.alerts.AlertManager;
import frc.utils.alerts.PeriodicAlert;
import frc.utils.commandsv3.GBCommand;
import frc.utils.driverstation.DriverStationUtil;
import java.nio.file.Path;
import org.wpilib.command3.Command;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;

class BatteryLimiter extends GBCommand {

  private static final int NUMBER_OF_SAMPLES_TAKEN_IN_AVERAGE = 50;
  private static final String LOW_BATTERY_TOPIC_NAME = "BatteryMessage/LowBattery";

  private final BooleanEntry lowBatteryEntry;
  private final LinearFilter voltageFilter;
  private double averageVoltage;

  public BatteryLimiter(String name) {
      super(name);
      this.voltageFilter = LinearFilter.movingAverage(NUMBER_OF_SAMPLES_TAKEN_IN_AVERAGE);
    this.averageVoltage = BatteryUtil.getCurrentVoltage();
    this.lowBatteryEntry =
        NetworkTableInstance.getDefault().getBooleanTopic(LOW_BATTERY_TOPIC_NAME).getEntry(false);
    lowBatteryEntry.set(false);

    AlertManager.addAlert(
        new PeriodicAlert(
            Alert.AlertType.WARNING,
            BatteryConstants.LOG_PATH + "/LowVoltageAt",
            () -> averageVoltage <= BatteryUtil.MIN_VOLTAGE,
            true));

    if (Robot.ROBOT_TYPE.isSimulation()) {
      CMDHandler.runPythonClass(Path.of("BatteryMessage"), IPs.SIMULATION_IP);
    }
  }

  private void setVoltageFilterToCurrentVoltage() {
    // Fills linear filter with battery voltage values instead of 1/NUMBER_OF_VALUES_IN_AVERAGE
    for (int i = 0; i < NUMBER_OF_SAMPLES_TAKEN_IN_AVERAGE; i++) {
      voltageFilter.calculate(BatteryUtil.getCurrentVoltage());
    }
  }

  private void showBatteryMessage() {
    if (!lowBatteryEntry.get()) {
      lowBatteryEntry.set(true);
    }
  }

  @Override
  public void initialize() {
    setVoltageFilterToCurrentVoltage();
  }

  @Override
  public void execute() {
    averageVoltage = voltageFilter.calculate(BatteryUtil.getCurrentVoltage());
    if (averageVoltage <= BatteryUtil.MIN_VOLTAGE && !DriverStationUtil.isMatch()) {
      showBatteryMessage();
    } else if (lowBatteryEntry.get()) {
      lowBatteryEntry.set(false);
    }
  }
}
