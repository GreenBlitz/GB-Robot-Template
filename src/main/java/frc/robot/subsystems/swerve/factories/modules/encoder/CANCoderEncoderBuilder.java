package frc.robot.subsystems.swerve.factories.modules.encoder;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import frc.constants.MathConstants;
import frc.robot.RobotConstants;
import frc.robot.hardware.interfaces.IAngleEncoder;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.Phoenix6Util;
import frc.robot.hardware.phoenix6.angleencoder.CANCoderEncoder;
import frc.robot.hardware.phoenix6.signal.Phoenix6SignalBuilder;
import frc.robot.subsystems.swerve.module.records.EncoderSignals;
import frc.utils.AngleUnit;
import frc.utils.alerts.Alert;

class CANCoderEncoderBuilder {

  private static final int APPLY_CONFIG_RETRIES = 5;

  private static CANcoderConfiguration buildEncoderConfig(int id) {
    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();

    encoderConfig.MagnetSensor.MagnetOffset = getCANCoderOffset(id);
    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint =
        MathConstants.COUNTER_CLOCKWISE_180DEG.getRotations();

    return encoderConfig;
  }

  static double getCANCoderOffset(int id) {
    return switch (id) {
      case 0 -> -0.285400390625;
      case 1 -> 0.072021484375;
      case 2 -> -0.2646484375;
      case 3 -> -0.259033203125;
      default -> 0;
    };
  }

  static IAngleEncoder buildEncoder(String logPath, Phoenix6DeviceID encoderDeviceID) {
    CANcoder cancoder = new CANcoder(encoderDeviceID.id(), encoderDeviceID.busChain().getCANBus());
    CANcoderConfiguration caNcoderConfiguration = buildEncoderConfig(encoderDeviceID.id());
    if (!Phoenix6Util.checkStatusCodeWithRetry(
            () -> cancoder.getConfigurator().apply(caNcoderConfiguration), APPLY_CONFIG_RETRIES)
        .isOK()) {
      new Alert(Alert.AlertType.ERROR, logPath + "ConfigurationFailAt", true).report();
    }

    return new CANCoderEncoder(logPath, cancoder, encoderDeviceID.busChain());
  }

  static EncoderSignals buildSignals(CANCoderEncoder encoder) {
    return new EncoderSignals(
        Phoenix6SignalBuilder.buildAngleSignal(
            encoder.getDevice().getPosition(),
            RobotConstants.DEFAULT_SIGNALS_FREQUENCY_HERTZ,
            AngleUnit.ROTATIONS,
            encoder.getBusChain()));
  }
}
