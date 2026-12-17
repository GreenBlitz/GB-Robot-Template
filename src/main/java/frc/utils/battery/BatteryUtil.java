package frc.utils.battery;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.system.RobotController;

public class BatteryUtil {

  public static final double DEFAULT_VOLTAGE = 12;
  public static final double MIN_VOLTAGE = 10.5;

  private static final Command limiter = new BatteryLimiter("BatteryLimiter");

  public static double getCurrentVoltage() {
    return RobotController.getBatteryVoltage();
  }

  public static void scheduleLimiter() {
    if (!Scheduler.getDefault().isScheduled(limiter)) {
      Scheduler.getDefault().schedule(limiter);
    }
  }

  public static void logStatus() {
    Logger.recordOutput(BatteryConstants.LOG_PATH + "/Voltage", getCurrentVoltage());
  }
}
