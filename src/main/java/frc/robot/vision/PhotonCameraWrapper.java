package frc.robot.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.utils.math.StandardDeviations2D;
import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

public class PhotonCameraWrapper implements VisionCamera, ObjectDetector, IndependentRobotPoseSupplier {

    private final String name;
    private final String logPath;
    private Pose3d robotRelativeCameraPose;

    private final PhotonCamera camera;
    private final PhotonPoseEstimator poseEstimator;
    private Optional<RobotPoseObservation> independentRobotPoseObservation;
    private Optional<DetectedObjectObservation> detectedObjectObservation;
    private Supplier<StandardDeviations2D> calculateMultiTagStdDevs;

    public PhotonCameraWrapper(String name, String logPath, Pose3d robotRelativeCameraPose){
        this.name = name;
        this.logPath = logPath;
        this.camera = new PhotonCamera(name);
        this.poseEstimator = new PhotonPoseEstimator(AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark),new Transform3d(robotRelativeCameraPose.getTranslation(),robotRelativeCameraPose.getRotation()));
        this.robotRelativeCameraPose = robotRelativeCameraPose;
        this.calculateMultiTagStdDevs = () -> VisionStdDevCalculations.DEFAULT_STD_DEVS;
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

    public void updateMultiTag() {
        independentRobotPoseObservation = Optional.empty();
        PhotonPipelineResult result = camera.getAllUnreadResults().get(0);

        Optional<EstimatedRobotPose> estimatedRobotPose = poseEstimator.estimateCoprocMultiTagPose(result)
                .or(() -> poseEstimator.estimateLowestAmbiguityPose(result));

        if (estimatedRobotPose.isPresent()) {
            EstimatedRobotPose estimatedPose = estimatedRobotPose.get();

            independentRobotPoseObservation = Optional.of(new RobotPoseObservation(
                    estimatedPose.timestampSeconds,
                    estimatedPose.estimatedPose.toPose2d(),
                    calculateMultiTagStdDevs.get(),
                    name
            ));
        }

        if (independentRobotPoseObservation.isPresent()) {
            Logger.recordOutput(logPath + "/IndependentRobotPoseObservation", independentRobotPoseObservation.get());
        }
    }

    @Override
    public void update(){

    }

    @Override
    public void periodic() {
        List<PhotonPipelineResult> results = camera.getAllUnreadResults();

        if (!results.isEmpty()) {
            // Grab the most recent frame
            var latestResult = results.get(results.size() - 1);

            if (latestResult.hasTargets()) {
                // Get the best target based on the sort order set in the PhotonVision UI
                PhotonTrackedTarget bestTarget = latestResult.getBestTarget();

                hasObject = true;
                targetYaw = bestTarget.getYaw();       // Horizontal angle (degrees)
                targetPitch = bestTarget.getPitch();   // Vertical angle (degrees)
                targetClassId = bestTarget.getDetectedObjectClassID();
                targetConfidence = bestTarget.getDetectedObjectConfidence();
            } else {
                hasObject = false;
            }
        }
    }

    public void setCalculateMultiTagStdDevs(Supplier<StandardDeviations2D> calculateMultiTagStdDevs) {
        this.calculateMultiTagStdDevs = calculateMultiTagStdDevs;
    }

    public List<DetectedObjectObservation> getRobotRelativeNeuralDetections() {
        if (pipeline.isNeuralDetecting()) {
            return (ArrayList<DetectedObjectObservation>) neuralDetections.clone();
        }
        return new ArrayList<>();
    }

}
