package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.interfaces.OrientationRequiringRobotPoseSupplier;
import frc.utils.angle2d.Angle2d;
import org.opencv.photo.Photo;

import java.util.List;
import java.util.Optional;

public class PhotonCameraWrapper implements VisionCamera, ObjectDetector, IndependentRobotPoseSupplier, OrientationRequiringRobotPoseSupplier {

    private final String name;
    private final String logPath;
    private Pose3d robotRelativeCameraPose;

    private final PhotonCamera

    public PhotonCameraWrapper(String name, String logPath, Pose3d robotRelativeCameraPose){
        this.name = name;
        this.logPath = logPath;
        this.robotRelativeCameraPose = robotRelativeCameraPose;
    }

    @Override
    public Optional<RobotPoseObservation> getIndependentRobotPose() {
        return Optional.empty();
    }

    @Override
    public List<DetectedObjectObservation> getRobotRelativeObjectTranslations() {
        return null;
    }

    @Override
    public Pose3d getRobotRelativeCameraPose() {
        return robotRelativeCameraPose;
    }

    @Override
    public void setRobotRelativeCameraPose(Pose3d robotRelativeCameraPose) {
        this.robotRelativeCameraPose = robotRelativeCameraPose;
    }

    @Override
    public String getName() {
        return null;
    }

    @Override
    public void update() {

    }

    @Override
    public void setRobotOrientation(Rotation3d robotOrientation) {

    }

    @Override
    public void setRobotOrientation(Angle2d robotYaw) {
        OrientationRequiringRobotPoseSupplier.super.setRobotOrientation(robotYaw);
    }

    @Override
    public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
        return Optional.empty();
    }
}
