package frc.robot.vision.cameras.limelight;

import frc.constants.field.Field;
import frc.robot.vision.DetectedObjectType;
import frc.utils.Filter;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.ToleranceMath;
import java.util.Arrays;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Function;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.shape.Rectangle2d;

public class LimelightFilters {

  public static final double DEFAULT_IN_FIELD_TOLERANCE_METERS = 0.1;
  public static final Angle2d DEFAULT_YAW_AT_ANGLE_TOLERANCE = Angle2d.fromDegrees(10);

  public static Filter detectedObjectFilter(Limelight limelight) {
    return Filter.nonFilteringFilter();
  }

  public static Filter megaTag1Filter(
      Limelight limelight,
      Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
      Supplier<Boolean> isYawCalibrated,
      double robotInFieldToleranceMeters,
      Angle2d yawAtAngleTolerance) {
    return MegaTagFilters.isRobotInField(
            () -> limelight.getMT1RawData().pose().getTranslation(), robotInFieldToleranceMeters)
        .and(
            MegaTagFilters.doesYawExistAtTimestamp(
                    () -> limelight.getMT1RawData().timestampSeconds(), wantedYawAtTimestamp)
                .implies(
                    MegaTagFilters.isYawAtExpectedAngle(
                        () ->
                            Angle2d.fromRotation2d(limelight.getMT1RawData().pose().getRotation()),
                        () ->
                            wantedYawAtTimestamp
                                .apply(limelight.getMT1RawData().timestampSeconds())
                                .get(),
                        isYawCalibrated,
                        yawAtAngleTolerance)));
  }

  public static Filter megaTag2Filter(
      Limelight limelight,
      Function<Double, Optional<Angle2d>> wantedYawAtTimestamp,
      Supplier<Boolean> isYawCalibrated,
      double robotInFieldToleranceMeters,
      Angle2d yawAtAngleTolerance) {
    return MegaTagFilters.isRobotInField(
            () -> limelight.getMT2RawData().pose().getTranslation(), robotInFieldToleranceMeters)
        .and(
            MegaTagFilters.doesYawExistAtTimestamp(
                    () -> limelight.getMT2RawData().timestampSeconds(), wantedYawAtTimestamp)
                .implies(
                    MegaTagFilters.isYawAtExpectedAngle(
                        () ->
                            Angle2d.fromRotation2d(limelight.getMT2RawData().pose().getRotation()),
                        () ->
                            wantedYawAtTimestamp
                                .apply(limelight.getMT2RawData().timestampSeconds())
                                .get(),
                        isYawCalibrated,
                        yawAtAngleTolerance)))
        .and(
            MegaTagFilters.isYawNotZero(
                () -> Angle2d.fromRotation2d(limelight.getMT2RawData().pose().getRotation())));
  }

  private static class ObjectDetectionFilters {

    private static Filter onlyTheseTypes(
        Supplier<String> objectNameSupplier, DetectedObjectType... types) {
      return Filter.orAll(
          Arrays.stream(types)
              .map(objectType ->
                  (Filter) () -> objectType.getName().equals(objectNameSupplier.get()))
              .toArray(Filter[]::new));
    }
  }

  private static class MegaTagFilters {

    private static Filter doesYawExistAtTimestamp(
        DoubleSupplier timestamp, Function<Double, Optional<Angle2d>> getYawAtTimestamp) {
      return () -> getYawAtTimestamp.apply(timestamp.getAsDouble()).isPresent();
    }

    private static Filter isYawAtExpectedAngle(
        Supplier<Angle2d> cameraSuppliedRobotYaw,
        Supplier<Angle2d> expectedYawSupplier,
        Supplier<Boolean> isExpectedYawCalibrated,
        Angle2d expectedYawTolerance) {
      return () ->
          !isExpectedYawCalibrated.get()
              || ToleranceMath.isNearWrapped(
                  expectedYawSupplier.get(), cameraSuppliedRobotYaw.get(), expectedYawTolerance);
    }

    private static Filter isYawNotZero(Supplier<Angle2d> robotYaw) {
      return () -> robotYaw.get().getRotations() != 0.0;
    }

    private static Filter isRobotInField(
        Supplier<Translation2d> robotTranslation, double toleranceMeters) {
      Rectangle2d field =
          new Rectangle2d(
              new Translation2d(-Field.LENGTH_METERS / 2, -Field.WIDTH_METERS / 2),
              new Translation2d(Field.LENGTH_METERS / 2, Field.WIDTH_METERS));
      return () -> field.getDistance(robotTranslation.get()) < toleranceMeters;
    }
  }
}
