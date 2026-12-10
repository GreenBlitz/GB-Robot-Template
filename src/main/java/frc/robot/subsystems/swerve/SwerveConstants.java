package frc.robot.subsystems.swerve;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import frc.utils.angle2d.Angle2d;
import frc.constants.MathConstants;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public record SwerveConstants(
    String logPath,
    String stateLogPath,
    String velocityLogPath,
    double velocityAt12VoltsMetersPerSecond,
    Angle2d maxAngularVelocityPerSecond,
    PIDController xMetersPIDController,
    PIDController yMetersPIDController,
    PIDController wraplessRotationDegreesPIDController,
    PIDController rotationDegreesPIDController,
    PPHolonomicDriveController pathPlannerHolonomicDriveController) {

  public SwerveConstants(
      String logPath,
      double velocityAt12VoltsMetersPerSecond,
      Angle2d maxAngularVelocityPerSecond,
      PIDConstants translationMetersPIDConstants,
      PIDConstants rotationDegreesPIDConstants) {
    this(
        logPath,
        logPath + "/State",
        logPath + "/Velocity",
        velocityAt12VoltsMetersPerSecond,
        maxAngularVelocityPerSecond,
        new PIDController(
            translationMetersPIDConstants.kP,
            translationMetersPIDConstants.kI,
            translationMetersPIDConstants.kD),
        new PIDController(
            translationMetersPIDConstants.kP,
            translationMetersPIDConstants.kI,
            translationMetersPIDConstants.kD),
        new PIDController(
            rotationDegreesPIDConstants.kP,
            rotationDegreesPIDConstants.kI,
            rotationDegreesPIDConstants.kD),
        new PIDController(
            rotationDegreesPIDConstants.kP,
            rotationDegreesPIDConstants.kI,
            rotationDegreesPIDConstants.kD),
        new PPHolonomicDriveController(translationMetersPIDConstants, rotationDegreesPIDConstants));

    this.rotationDegreesPIDController.enableContinuousInput(
        MathConstants.CLOCKWISE_180DEG.getDegrees(),
        MathConstants.COUNTER_CLOCKWISE_180DEG.getDegrees());
  }

  static final Angle2d WHEEL_RADIUS_CALIBRATION_VELOCITY_PER_SECOND =
      Angle2d.fromRotations(0.5);

  public static final double AIM_ASSIST_MAGNITUDE_FACTOR = 4;

  public static final double MIN_COLLISION_G_FORCE = 2;

  public static final Pose2d DEADBANDS = new Pose2d(0.0092, 0.0092, Angle2d.fromRadians(0.0115).toRotation2d());
  static final Angle2d CALIBRATION_MODULE_ANGLE_TOLERANCE = Angle2d.fromDegrees(3);
  static final Angle2d CALIBRATION_MODULE_ANGULAR_VELOCITY_PER_SECOND_DEADBAND =
      Angle2d.fromDegrees(3);
}
