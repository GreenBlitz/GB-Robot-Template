package frc.constants.field;

import frc.utils.angle2d.Angle2d;
import frc.utils.driverstation.DriverStationUtil;
import frc.utils.math.AngleTransform;
import frc.utils.math.FieldMath;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.shape.Rectangle2d;

public class Field {

	public static final Alliance RELATIVE_FIELD_CONVENTION_ALLIANCE = Alliance.BLUE;

	public static boolean isFieldConventionAlliance() {
		return DriverStationUtil.getAlliance() == RELATIVE_FIELD_CONVENTION_ALLIANCE;
	}

	public static final double LENGTH_METERS = 17.548225;
	public static final double WIDTH_METERS = 8.0518;
    public static final Rectangle2d FIELD =
            new Rectangle2d(
              new Translation2d(-LENGTH_METERS / 2, -WIDTH_METERS / 2),
              new Translation2d(LENGTH_METERS / 2, WIDTH_METERS));

	public static Pose2d getAllianceRelative(Pose2d pose2d) {
		return new Pose2d(getAllianceRelative(pose2d.getTranslation()), getAllianceRelative(pose2d.getRotation()));
	}

	public static Translation2d getAllianceRelative(Translation2d translation) {
		return isFieldConventionAlliance() ? translation : FieldMath.mirror(translation, true, true);
	}

	public static Rotation2d getAllianceRelative(Rotation2d rotation) {
		return isFieldConventionAlliance() ? rotation : FieldMath.transformAngle(rotation, AngleTransform.INVERT);
	}

	public static Angle2d getAllianceRelative(Angle2d angle) {
		return isFieldConventionAlliance() ? angle : FieldMath.transformAngle(angle, AngleTransform.INVERT);
	}

	public static Pose3d getAllianceRelative(Pose3d pose) {
		return new Pose3d(getAllianceRelative(pose.getTranslation()), getAllianceRelative(pose.getRotation()));
	}

	public static Translation3d getAllianceRelative(Translation3d translation) {
		return isFieldConventionAlliance() ? translation : FieldMath.mirror(translation, true, true);
	}

	public static Rotation3d getAllianceRelative(Rotation3d rotation) {
		return isFieldConventionAlliance()
			? rotation
			: FieldMath.transformAngle(rotation, AngleTransform.KEEP, AngleTransform.KEEP, AngleTransform.INVERT);
	}

}
