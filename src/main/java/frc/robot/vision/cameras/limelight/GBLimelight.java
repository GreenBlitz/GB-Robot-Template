package frc.robot.vision.cameras.limelight;

import com.limelightvision.CameraIntrinsics;
import com.limelightvision.DetectorTarget;
import com.limelightvision.HardwareData;
import com.limelightvision.IMUData;
import com.limelightvision.IMUMode;
import com.limelightvision.LEDMode;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateConfig;
import com.limelightvision.PoseEstimateType;
import com.limelightvision.LimelightTarget;
import com.limelightvision.RetroTarget;
import frc.robot.vision.DetectedObjectObservation;
import frc.robot.vision.RobotPoseObservation;
import frc.robot.vision.cameras.limelight.inputs.LimelightInputsSet;
import frc.robot.vision.interfaces.IndependentRobotPoseSupplier;
import frc.robot.vision.interfaces.ObjectDetector;
import frc.robot.vision.interfaces.OrientationRequiringRobotPoseSupplier;
import frc.utils.Conversions;
import frc.utils.Filter;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.StandardDeviations2D;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.math.geometry.*;

public class GBLimelight implements ObjectDetector, IndependentRobotPoseSupplier, OrientationRequiringRobotPoseSupplier, AutoCloseable {

	private final Limelight limelight;
	private final String logPath;
	private final Pose3d robotRelativeCameraPose;

	private final ArrayList<DetectedObjectObservation> neuralDetections;
	private final ArrayList<DetectedObjectObservation> colorDetections;

	private final LimelightInputsSet inputs = new LimelightInputsSet();
	private LimelightResults frame = new LimelightResults();
	private boolean hasNewFrame;
	private boolean mt1Updated;
	private boolean mt2Updated;
	private boolean detectionsUpdated;

	private PoseEstimate mt1RawData = new PoseEstimate();
	private PoseEstimate mt2RawData = new PoseEstimate();
	private Optional<RobotPoseObservation> mt1PoseObservation = Optional.empty();
	private Optional<RobotPoseObservation> mt2PoseObservation = Optional.empty();

	private Function<DetectorTarget, Boolean> neuralDetectionFilter;
	private Function<RetroTarget, Boolean> colorDetectionFilter;
	private Filter mt1PoseFilter;
	private Filter mt2PoseFilter;

	private Supplier<StandardDeviations2D> calculateMT1StdDevs;
	private Supplier<StandardDeviations2D> calculateMT2StdDevs;

	private LimelightPipeline pipeline;

	/**
	 * Creates a Limelight camera using our team's pose filters.
	 *
	 * <p>LimelightLib 2 introduced optional MegaTag pose filters. We've disabled them for now
	 * while we evaluate how they affect our measurements. Basic validity checks still apply.
	 */
	public GBLimelight(String name, String logPathPrefix, Pose3d robotRelativeCameraPose, LimelightPipeline pipeline) {
		this.limelight = new Limelight(name, robotRelativeCameraPose)
			.withPoseEstimateConfig_MT1(PoseEstimateConfig.noFiltering())
			.withPoseEstimateConfig_MT2(PoseEstimateConfig.noFiltering());
		this.logPath = logPathPrefix + "/" + name;

		this.robotRelativeCameraPose = robotRelativeCameraPose;

		this.neuralDetections = new ArrayList<>();
		this.colorDetections = new ArrayList<>();

		this.neuralDetectionFilter = rawDetection -> true;
		this.colorDetectionFilter = rawTarget -> true;
		this.mt1PoseFilter = Filter.nonFilteringFilter();
		this.mt2PoseFilter = Filter.nonFilteringFilter();

		this.calculateMT1StdDevs = () -> LimelightStdDevCalculations.DEFAULT_STD_DEVS;
		this.calculateMT2StdDevs = () -> LimelightStdDevCalculations.DEFAULT_STD_DEVS;

		setPipeline(pipeline);
	}

	/** Read the latest frame once. All pipeline updates use this capture until the next hardware update. */
	public void updateHardwareInputs() {
		clearFrameOutputs();
		var hardware = inputs.hardwareInputs();
		long previousTimestamp = hardware.receiveTimestampNanos;
		LimelightResults previousFrame = frame;
		boolean replay = Logger.hasReplaySource();
		// Replay supplies the same bytes and receive time as the live NetworkTables sample.
		if (replay) {
			Logger.processInputs(logPath, hardware);
		} else {
			var sample = limelight.getLatestRawFrame();
			hardware.rawFrame = sample.value;
			hardware.receiveTimestampNanos = sample.timestamp;
		}

		if (hardware.receiveTimestampNanos != previousTimestamp) {
			frame = Limelight.decode(hardware.rawFrame, hardware.receiveTimestampNanos);
		}
		if (!replay) {
			hardware.connected = frame.receiveTimestampSeconds > 0 && frame.getAgeSeconds() <= Limelight.STALE_FRAME_SECONDS;
			hardware.temperatureCelsius = frame.hardware.cpuTempCelsius;
			Logger.processInputs(logPath, hardware);
		}

		double captureTimestamp = getFrameTimestampSeconds();
		boolean repeated = frame.frameIndex >= 0 && frame.frameIndex == previousFrame.frameIndex
			&& frame.pipelineIndex == previousFrame.pipelineIndex;
		hasNewFrame = hardware.connected && frame.error.isEmpty() && !repeated
			&& frame.pipelineIndex == pipeline.getPipelineIndex()
			&& hardware.receiveTimestampNanos > previousTimestamp
			&& captureTimestamp > 0 && captureTimestamp <= frame.receiveTimestampSeconds;

		Logger.recordOutput(logPath + "/frameIndex", frame.frameIndex);
		Logger.recordOutput(logPath + "/captureTimestampSeconds", captureTimestamp);
		Logger.recordOutput(logPath + "/pipelineIndex", frame.pipelineIndex);
		Logger.recordOutput(logPath + "/pipelineType", frame.pipelineType);
		Logger.recordOutput(logPath + "/cpuUsagePercent", frame.hardware.cpuUsagePercent);
		Logger.recordOutput(logPath + "/ramUsagePercent", frame.hardware.ramUsagePercent);
		Logger.recordOutput(logPath + "/hasNewFrame", hasNewFrame);
	}

	// Replay rebuilds every pipeline from RawFrame. Reading separate log entries could mix exposures.
	private void logInputs(String path, LoggableInputs pipelineInputs) {
		if (!Logger.hasReplaySource()) {
			Logger.processInputs(logPath + path, pipelineInputs);
		}
	}

	private void clearFrameOutputs() {
		hasNewFrame = false;
		mt1Updated = false;
		mt2Updated = false;
		detectionsUpdated = false;
		mt1PoseObservation = Optional.empty();
		mt2PoseObservation = Optional.empty();
		neuralDetections.clear();
		colorDetections.clear();
	}

	public void updateNeuralDetection() {
		if (pipeline.isNeuralDetecting() && hasNewFrame && !detectionsUpdated) {
			detectionsUpdated = true;
			inputs.neuralDetectionInputs().update(frame);
			logInputs("/neuralDetectionInputs", inputs.neuralDetectionInputs());

			for (DetectorTarget target : getRawDetections()) {
				if (neuralDetectionFilter.apply(target)) {
					addDetection(neuralDetections, target.classId, target);
				}
			}
			Logger.recordOutput(logPath + "/neuralDetections", neuralDetections.toArray(DetectedObjectObservation[]::new));
		}
	}

	public void updateColorDetection() {
		if (pipeline.isColorDetecting() && hasNewFrame && !detectionsUpdated) {
			detectionsUpdated = true;
			inputs.colorDetectionInputs().update(frame);
			logInputs("/colorDetectionInputs", inputs.colorDetectionInputs());

			for (RetroTarget target : getRawTargets()) {
				if (colorDetectionFilter.apply(target)) {
					addDetection(colorDetections, 0, target);
				}
			}
			Logger.recordOutput(logPath + "/colorDetections", colorDetections.toArray(DetectedObjectObservation[]::new));
		}
	}

	private void addDetection(List<DetectedObjectObservation> detections, int classId, LimelightTarget target) {
		pipeline.getDetectedObjectType(classId).ifPresent(objectType -> {
			DetectedObjectObservation observation = ObjectDetectionMath.getDetectedObjectObservation(
				robotRelativeCameraPose,
				objectType,
				Angle2d.fromDegrees(target.txDegreesNoCrosshair),
				Angle2d.fromDegrees(target.tyDegreesNoCrosshair),
				getFrameTimestampSeconds()
			);
			if (!observation.robotRelativeObjectTranslation().equals(Translation3d.ZERO)) {
				detections.add(observation);
			}
		});
	}

	public void updateMT1() {
		if (pipeline.isUsingMT() && hasNewFrame && !mt1Updated) {
			mt1Updated = true;
			mt1RawData = limelight.getPoseEstimate(frame, PoseEstimateType.MT1_WPIBLUE);
			inputs.mt1Inputs().update(frame, mt1RawData);
			logInputs("/mt1Inputs", inputs.mt1Inputs());

			mt1PoseObservation = getPoseObservation(logPath + "/mt1", mt1RawData, mt1PoseFilter, calculateMT1StdDevs);
		}
	}

	public void updateMT2() {
		if (pipeline.isUsingMT() && hasNewFrame && !mt2Updated) {
			mt2Updated = true;
			mt2RawData = limelight.getPoseEstimate(frame, PoseEstimateType.MT2_WPIBLUE);
			inputs.mt2Inputs().update(frame, mt2RawData);
			logInputs("/mt2Inputs", inputs.mt2Inputs());

			mt2PoseObservation = getPoseObservation(logPath + "/mt2", mt2RawData, mt2PoseFilter, calculateMT2StdDevs);
		}
	}

	private Optional<RobotPoseObservation> getPoseObservation(
		String path,
		PoseEstimate estimate,
		Filter filter,
		Supplier<StandardDeviations2D> calculateStdDevs
	) {
		boolean valid = frame.valid && estimate.isValid() && estimate.reportedTagCount > 0 && !estimate.pose.equals(Pose2d.ZERO);
		boolean passesFilter = valid && filter.passesFilter();
		Logger.recordOutput(path + "/passesFilter", passesFilter);
		if (!valid) {
			return Optional.empty();
		}

		var observation = new RobotPoseObservation(estimate.timestampSeconds, estimate.pose, calculateStdDevs.get(), getName());
		observation.log(path + "/poseObservation");
		return passesFilter ? Optional.of(observation) : Optional.empty();
	}

	public boolean hasNewFrame() {
		return hasNewFrame;
	}

	/** The current exposure, including frames with zero targets. Treat the library's data as read-only. */
	public Optional<LimelightResults> getNewFrame() {
		return hasNewFrame ? Optional.of(frame) : Optional.empty();
	}

	public LimelightPipeline getPipeline() {
		return pipeline;
	}

	/** The last reported pipeline may differ from the requested pipeline while switching. */
	public int getCurrentPipelineIndex() {
		return (int) frame.pipelineIndex;
	}

	public boolean hasTarget() {
		return hasNewFrame && frame.valid;
	}

	public int getTargetCount() {
		return hasNewFrame ? frame.getTargetCount() : 0;
	}

	/** Returns NaN when there is no new valid target. */
	public double getTargetDistanceMeters() {
		return hasTarget() ? frame.targetDistanceMeters : Double.NaN;
	}

	public double getCaptureLatencyMillis() {
		return frame.captureLatencyMillis;
	}

	public double getTargetingLatencyMillis() {
		return frame.targetingLatencyMillis;
	}

	public double getFocusMetric() {
		return frame.focusMetric;
	}

	// These objects belong to the cached frame. Treat them as read-only.
	public HardwareData getHardwareData() {
		return frame.hardware;
	}

	public IMUData getIMUData() {
		return frame.imu;
	}

	public CameraIntrinsics getCameraIntrinsics() {
		return frame.intrinsics;
	}

	public long getFrameIndex() {
		return frame.frameIndex;
	}

	public double getFrameTimestampSeconds() {
		return frame.receiveTimestampSeconds - Conversions.milliSecondsToSeconds(frame.captureLatencyMillis + frame.targetingLatencyMillis);
	}

	public boolean isConnected() {
		return inputs.hardwareInputs().connected;
	}

	public double getTemperatureCelsius() {
		return inputs.hardwareInputs().temperatureCelsius;
	}

	public String getName() {
		return limelight.getName();
	}

	public Pose3d getRobotRelativeCameraPose() {
		return robotRelativeCameraPose;
	}

	@Override
	public List<DetectedObjectObservation> getRobotRelativeObjectTranslations() {
		if (pipeline.isNeuralDetecting()) {
			return getRobotRelativeNeuralDetections();
		} else if (pipeline.isColorDetecting()) {
			return getRobotRelativeColorDetections();
		}
		return new ArrayList<>();
	}

	@Override
	public Optional<RobotPoseObservation> getIndependentRobotPose() {
		return mt1PoseObservation;
	}

	@Override
	public Optional<RobotPoseObservation> getOrientationRequiringRobotPose() {
		return mt2PoseObservation;
	}

	public List<DetectedObjectObservation> getRobotRelativeNeuralDetections() {
		if (pipeline.isNeuralDetecting()) {
			return new ArrayList<>(neuralDetections);
		}
		return new ArrayList<>();
	}

	public List<DetectedObjectObservation> getRobotRelativeColorDetections() {
		if (pipeline.isColorDetecting()) {
			return new ArrayList<>(colorDetections);
		}
		return new ArrayList<>();
	}

	public Function<DetectorTarget, Boolean> getNeuralDetectionFilter() {
		return neuralDetectionFilter;
	}

	public Function<RetroTarget, Boolean> getColorDetectionFilter() {
		return colorDetectionFilter;
	}

	public Filter getMt1PoseFilter() {
		return mt1PoseFilter;
	}

	public Filter getMt2PoseFilter() {
		return mt2PoseFilter;
	}

	@Override
	public void setRobotOrientation(Rotation3d robotOrientation) {
		limelight.setRobotOrientation(
			Math.toDegrees(robotOrientation.getZ()),
			0,
			Math.toDegrees(robotOrientation.getY()),
			0,
			Math.toDegrees(robotOrientation.getX()),
			0,
			true
		);
	}

	public void setPipeline(LimelightPipeline pipeline) {
		if (this.pipeline != pipeline) {
			clearFrameOutputs();
		}
		this.pipeline = pipeline;
		limelight.setPipelineIndex(pipeline.getPipelineIndex());
	}

	public void setLEDMode(LEDMode mode) {
		limelight.setLEDMode(mode);
	}

	public void setPriorityTagIDOverride(int tagId) {
		limelight.setPriorityTagIDOverride(tagId);
	}

	public void clearPriorityTagIDOverride() {
		limelight.clearPriorityTagIDOverride();
	}

	public void setFiducialIDFiltersOverride(int[] tagIds) {
		limelight.setFiducialIDFiltersOverride(tagIds);
	}

	public void clearFiducialIDFiltersOverride() {
		limelight.clearFiducialIDFiltersOverride();
	}

	public void setThrottle(int throttle) {
		limelight.setThrottle(throttle);
	}

	public void setIMUMode(IMUMode mode) {
		limelight.setIMUMode(mode);
	}

	public void triggerSnapshot() {
		limelight.triggerSnapshot();
	}

	public void setNeuralDetectionFilter(Function<DetectorTarget, Boolean> neuralDetectionFilter) {
		this.neuralDetectionFilter = neuralDetectionFilter;
	}

	public void setColorDetectionFilter(Function<RetroTarget, Boolean> colorDetectionFilter) {
		this.colorDetectionFilter = colorDetectionFilter;
	}

	public void setMT1PoseFilter(Filter mt1RobotPoseFilter) {
		this.mt1PoseFilter = mt1RobotPoseFilter;
	}

	public void setMT2PoseFilter(Filter mt2RobotPoseFilter) {
		this.mt2PoseFilter = mt2RobotPoseFilter;
	}

	public void setMT1StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT1StdDevs) {
		this.calculateMT1StdDevs = calculateMT1StdDevs;
	}

	public void setMT2StdDevsCalculation(Supplier<StandardDeviations2D> calculateMT2StdDevs) {
		this.calculateMT2StdDevs = calculateMT2StdDevs;
	}

	protected LimelightTarget2dValues getTarget2dValues() {
		if (detectionsUpdated) {
			return pipeline.isNeuralDetecting() ? inputs.neuralDetectionInputs().target2dValues : inputs.colorDetectionInputs().target2dValues;
		}
		return hasNewFrame ? LimelightTarget2dValues.fromFrame(frame) : new LimelightTarget2dValues();
	}

	protected DetectorTarget[] getRawDetections() {
		return hasNewFrame && frame.valid ? frame.detectorTargets : new DetectorTarget[0];
	}

	protected RetroTarget[] getRawTargets() {
		return hasNewFrame && frame.valid ? frame.retroTargets : new RetroTarget[0];
	}

	protected Pose3d getMT1PrimaryTagPoseInCameraSpace() {
		return inputs.mt1Inputs().primaryTagPoseInCameraSpace;
	}

	protected Pose3d getMT2PrimaryTagPoseInCameraSpace() {
		return inputs.mt2Inputs().primaryTagPoseInCameraSpace;
	}

	protected PoseEstimate getMT1RawData() {
		return mt1RawData;
	}

	protected PoseEstimate getMT2RawData() {
		return mt2RawData;
	}

	@Override
	public void close() {
		limelight.close();
	}

}
