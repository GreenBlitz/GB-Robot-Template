package frc.robot.autonomous;

import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import frc.utils.angle2d.Angle2d;

public class AutonomousConstants {

	public static final String LOG_PATH_PREFIX = "Autonomous";

	public static final double PATHFINDING_DEADBAND_METERS = 0.5;

	public static final PathConstraints DEFAULT_PATHFINDING_CONSTRAINTS = new PathConstraints(
		4.200,
		2.000,
		Angle2d.fromDegrees(540).getRadians(),
		Angle2d.fromDegrees(720).getRadians()
	);

	public static final Pose2d DEFAULT_IS_NEAR_END_OF_PATH_TOLERANCE = new Pose2d(0.05, 0.05, Angle2d.fromDegrees(1).toRotation2d());
	public static final Pose2d DEFAULT_STUCK_IS_NEAR_END_OF_PATH_TOLERANCE = new Pose2d(0.2, 0.2, Angle2d.fromDegrees(10).toRotation2d());

	public static final double TIME_TO_WAIT_TO_CLOSE_INTAKE_AFTER_PATH_END_SECONDS = 4.0;
	public static final double TIME_TO_WAIT_TO_START_SHOOTING_AFTER_AUTO_START = 2.0;
	public static final double TIME_TO_WAIT_TO_START_WIGGLE_AFTER_PATH_END = 0.0;
	public static final double TIME_BETWEEN_WIGGLES_SECONDS = 0.3;
	public static final double TIME_TO_WAIT_AT_DEPOT = 2;
	public static final Angle2d WIGGLE_RANGE = Angle2d.fromDegrees(5);
	public static final double TIME_TO_WAIT_TO_START_PASSING_AFTER_PUSH_AUTO_START = 2;
	public static final double TIME_TO_PASS_IN_PUSH_AUTO = 7;
	public static final double TIME_FOR_FIRST_INTAKE_OPEN_IN_PUSH_AUTO = 10;
	public static final double TIME_FOR_FIRST_OUTTAKE_IN_PUSH_AUTO = 1.5;
	public static final double TIME_FOR_SECOND_INTAKE_OPEN_IN_PUSH_AUTO = 4.2;
	public static final double TIME_FOR_SECOND_OUTTAKE_IN_PUSH_AUTO = 1.75;
	public static final double STEAL_START_SECOND_SINCE_AUTO_BEGAN = 3.5;
	public static final double SIDE_STEAL_START_SECOND_SINCE_AUTO_BEGAN = 3.5;
	public static final double TIME_BETWEEN_BALLS_TO_RETURN_TO_MIDDLE_SECONDS = 1.0;
	public static final double TIME_BEFORE_AUTO_END_TO_RETURN_TO_MIDDLE_SECONDS_ON_OUTPOST_START = 4.0;
	public static final double TIME_BEFORE_AUTO_END_TO_RETURN_TO_MIDDLE_SECONDS_ON_DEPOT_START = 6.0;
	public static final double MINIMUM_TIME_AFTER_STARTING_TO_SHOOT_TO_RETURN_TO_MIDDLE = 1.0;

	public static final Double DEFAULT_STUCK_DEBOUNCE_SECONDS = 2.0;

}
