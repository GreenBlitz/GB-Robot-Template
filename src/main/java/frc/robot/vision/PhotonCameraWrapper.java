package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.interfaces.OrientationRequiringRobotPoseSupplier;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.StandardDeviations2D;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;

import java.util.List;
import java.util.Optional;
import java.util.function.Function;

public class PhotonCameraWrapper implements VisionCamera, ObjectDetector, IndependentRobotPoseSupplier, OrientationRequiringRobotPoseSupplier {

    private final String name;
    private final String logPath;
    private Pose3d robotRelativeCameraPose;

    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;
    private Optional<RobotPoseObservation> independentRobotPoseObservation;
    private Function<EstimatedRobotPose, StandardDeviations2D> calculateIndependentStdDevs;

    public PhotonCameraWrapper(String name, String logPath, Pose3d robotRelativeCameraPose){
        this.name = name;
        this.logPath = logPath;
        this.camera = new PhotonCamera(name);
        this.poseEstimator = new PhotonPoseEstimator(AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark),new Transform3d(robotRelativeCameraPose.getTranslation(),robotRelativeCameraPose.getRotation()));
        this.robotRelativeCameraPose = robotRelativeCameraPose;
        this.calculateIndependentStdDevs = estimatedRobotPose -> VisionStdDevCalculations.DEFAULT_STD_DEVS;
    }

    @Override
    public Optional<RobotPoseObservation> getIndependentRobotPose() {
        return independentRobotPoseObservation;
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
        return name;
    }

    @Override
    public void update() {
        independentRobotPoseObservation = Optional.empty();
        PhotonPipelineResult result = camera.getAllUnreadResults().get(0);

        Optional<EstimatedRobotPose> estimatedRobotPose = poseEstimator.estimateCoprocMultiTagPose(result)
                .or(() -> poseEstimator.estimateLowestAmbiguityPose(result));

        if (estimatedRobotPose.isPresent()) {
            EstimatedRobotPose estimatedPose = estimatedRobotPose.get();

            independentRobotPoseObservation = Optional.of(new RobotPoseObservation(
                    estimatedPose.timestampSeconds,
                    estimatedPose.estimatedPose.toPose2d(),
                    calculateIndependentStdDevs.apply(estimatedPose),
                    name
            ));
        }

        if (independentRobotPoseObservation.isPresent()) {
            Logger.recordOutput(logPath + "/IndependentRobotPoseObservation", independentRobotPoseObservation.get());
        }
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
