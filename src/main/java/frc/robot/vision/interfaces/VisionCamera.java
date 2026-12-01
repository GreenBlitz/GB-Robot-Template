package frc.robot.vision.interfaces;

import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
import frc.utils.Filter;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.math.StandardDeviations2D;

import java.util.List;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;

public interface VisionCamera {

        String getName();

        void update();

        void updateNeuralDetection();

        void updateColorDetection();

        void updateMT1();

        void updateMT2();

        void updateHardwareInputs();

        Filter getMt1PoseFilter();

        Filter getMt2PoseFilter();

        void setRobotOrientation(Rotation3d robotOrientation);

        List<DetectedObjectObservation> getRobotRelativeObjectTranslations();

        Optional<RobotPoseObservation> getIndependentRobotPose();

        Optional<RobotPoseObservation> getOrientationRequiringRobotPose();

        void setNeuralDetectionFilter(Function<LimelightHelpers.RawDetection, Boolean> neuralDetectionFilter);

        void setColorDetectionFilter(Function<LimelightHelpers.RawTarget, Boolean> colorDetectionFilter);

        void setMT1PoseFilter(Filter mt1RobotPoseFilter);

        void setMT2PoseFilter(Filter mt2RobotPoseFilter);

        void setMT1StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT1StdDevs);

        void setMT2StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT2StdDevs);
}