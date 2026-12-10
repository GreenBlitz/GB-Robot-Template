package frc.robot.hardware.phoenix6.signal;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import frc.robot.hardware.signal.AngleSignal;
import frc.utils.AngleUnit;
import frc.utils.angle2d.Angle2d;
import frc.utils.TimedValue;
import frc.utils.time.TimeUtil;
import org.wpilib.math.geometry.Rotation2d;

public class Phoenix6LatencySignal extends AngleSignal implements SignalGetter {

  private final StatusSignal<?> signal;
  private final StatusSignal<?> slopeSignal;

  protected Phoenix6LatencySignal(
      String name, StatusSignal<?> signal, StatusSignal<?> slopeSignal, AngleUnit angleUnit) {
    super(name, angleUnit);
    this.signal = signal;
    this.slopeSignal = slopeSignal;
  }

  @Override
  protected void updateValue(TimedValue<Angle2d> timedValue) {
    timedValue.setValue(
        angleUnit.toAngle2d(
            BaseStatusSignal.getLatencyCompensatedValueAsDouble(signal, slopeSignal)));
    timedValue.setTimestamp(TimeUtil.getCurrentTimeSeconds());
  }

  /** For using refresh all with more signals... */
  @Override
  public StatusSignal<?> getSignal() {
    return signal;
  }

  public StatusSignal<?> getSlopeSignal() {
    return slopeSignal;
  }
}
