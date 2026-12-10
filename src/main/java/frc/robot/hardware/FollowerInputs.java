package frc.robot.hardware;

import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;

@AutoLog
public class FollowerInputs {

  public FollowerData followerData = new FollowerData(true, new Angle2d(), 0);

  public record FollowerData(boolean connected, Angle2d position, double voltage) {}
}
