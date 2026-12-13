package frc.robot.vision.cameras.photon;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
import frc.robot.vision.VisionCamera;
import frc.robot.vision.VisionStdDevCalculations;
import frc.robot.vision.cameras.VisionCameraPipeline;
import frc.robot.vision.cameras.limelight.ObjectDetectionMath;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.utils.angle2d.Angle2d;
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
    private VisionCameraPipeline pipeline;

    private Optional<RobotPoseObservation> independentRobotPoseObservation;
    private Optional<DetectedObjectObservation> neuralDetections;


    private Supplier<StandardDeviations2D> calculateMultiTagStdDevs;

    public PhotonCameraWrapper(String name, String logPath, Pose3d robotRelativeCameraPose,VisionCameraPipeline pipeline){
        this.name = name;
        this.logPath = logPath;
        this.camera = new PhotonCamera(name);
        this.poseEstimator = new PhotonPoseEstimator(AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark),new Transform3d(robotRelativeCameraPose.getTranslation(),robotRelativeCameraPose.getRotation()));
        this.robotRelativeCameraPose = robotRelativeCameraPose;
        this.pipeline = pipeline;
        this.calculateMultiTagStdDevs = () -> VisionStdDevCalculations.DEFAULT_STD_DEVS;
        this.neuralDetections = Optional.empty();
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
    public void update() {
        if (pipeline.isUsingTags()) {
            updateMultiTag();
        }
        if (pipeline.isNeuralDetecting()) {
            updateNeuralObjectDetection();
        }
        if (pipeline.isColorDetecting()) {
            updateColorObjectDetection();
        }
    }

        public void updateNeuralObjectDetection(List<PhotonPipelineResult> unreadResults) {
        neuralDetections = Optional.empty();
            if (!unreadResults.isEmpty()) {
                for(PhotonPipelineResult result : (PhotonPipelineResult[]) unreadResults.toArray()){
                    if (result.hasTargets()) {
                        PhotonTrackedTarget bestTarget = result.ge();
                        pipeline.getDetectedObjectType(bestTarget.fiducialId).ifPresent(objectType -> {
                            DetectedObjectObservation observation = ObjectDetectionMath.getDetectedObjectObservation(
                                    robotRelativeCameraPose,
                                    objectType,
                                    Angle2d.fromDegrees(bestTarget.),
                                    Angle2d.fromDegrees(bestTarget.tync()),
                                    bestTarget(getTarget2dValues())
                            );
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
