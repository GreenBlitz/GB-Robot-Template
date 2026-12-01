package frc.robot.vision.cameras.limelight;

import frc.robot.vision.interfaces.VisionCamera;
import frc.utils.Filter;
import frc.utils.limelight.LimelightHelpers;
import frc.utils.math.StandardDeviations2D;

import java.util.function.Function;
import java.util.function.Supplier;

public interface LimelightCamera extends VisionCamera {

    void updateMT1();
    void updateMT2();
    void updateNeuralDetection();
    void updateColorDetection();

    Filter getMt1PoseFilter();
    Filter getMt2PoseFilter();
    void setMT1PoseFilter(Filter filter);
    void setMT2PoseFilter(Filter filter);

    void setMT1StdDevsCalculation(Supplier<StandardDeviations2D> calculation);
    void setMT2StdDevsCalculation(Supplier<StandardDeviations2D> calculation);

    void setNeuralDetectionFilter(Function<LimelightHelpers.RawDetection, Boolean> filter);
    void setColorDetectionFilter(Function<LimelightHelpers.RawTarget, Boolean> filter);

    void setPipeline(LimelightPipeline pipeline);

}