package frc.robot.vision;

import frc.utils.math.StandardDeviations2D;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;

public record RobotPoseObservation(double timestampSeconds, Pose2d robotPose, StandardDeviations2D stdDevs, String sourceCamera) {

	public RobotPoseObservation() {
		this(0, new Pose2d(), new StandardDeviations2D(), "none");
	}

	/** Log fields separately because AdvantageKit records don't support strings. */
	public void log(String path) {
		Logger.recordOutput(path + "/timestampSeconds", timestampSeconds);
		Logger.recordOutput(path + "/robotPose", robotPose);
		Logger.recordOutput(path + "/stdDevs", stdDevs);
		Logger.recordOutput(path + "/sourceCamera", sourceCamera);
	}

}
