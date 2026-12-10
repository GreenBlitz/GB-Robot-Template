package frc.robot.hardware.phoenix6.imu;

import frc.utils.angle2d.Angle2d;
import frc.robot.hardware.interfaces.IIMU;
import frc.robot.hardware.phoenix6.Phoenix6Device;
import org.wpilib.math.geometry.Rotation2d;

public class Pigeon2IMU extends Phoenix6Device implements IIMU {

  private final Pigeon2Wrapper imu;

  public Pigeon2IMU(String logPath, Pigeon2Wrapper imu) {
    super(logPath, imu.getBusChain());
    this.imu = imu;
    imu.optimizeBusUtilization();
  }

  @Override
  public void setYaw(Angle2d yaw) {
    imu.setYaw(yaw);
  }

  @Override
  public Pigeon2Wrapper getDevice() {
    return imu;
  }
}
