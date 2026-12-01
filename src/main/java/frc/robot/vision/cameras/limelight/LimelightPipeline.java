package frc.robot.vision.cameras.limelight;

import frc.robot.vision.DetectedObjectType;
import frc.utils.alerts.Alert;

import java.util.Optional;


public enum LimelightPipeline {

	APRIL_TAG(0, true, true),
	NEURAL_DETECTION(1, false, false, true, false, new DetectedObjectType[0]),
	COLOR_DETECTION(2, false, false, false, true, new DetectedObjectType[0]);

	private final int pipelineIndex;
	private final boolean isUsingMT1;
	private final boolean isUsingMT2;
	private final boolean isNeuralDetecting;
	private final boolean isColorDetecting;
	private final DetectedObjectType[] detectedObjectTypes;

	LimelightPipeline(
		int pipelineIndex,
		boolean isUsingMT1,
		boolean isUsingMT2,
		boolean isNeuralDetecting,
		boolean isColorDetecting,
		DetectedObjectType[] detectedObjectTypes
	) {
		this.pipelineIndex = pipelineIndex;
		this.isUsingMT1 = isUsingMT1;
		this.isUsingMT2 = isUsingMT2;
		this.isNeuralDetecting = isNeuralDetecting;
		this.isColorDetecting = isColorDetecting;
		this.detectedObjectTypes = detectedObjectTypes;
	}

	LimelightPipeline(int pipelineIndex, boolean isUsingMT1,boolean isUsingMT2) {
		this(pipelineIndex, isUsingMT1, isUsingMT2, false, false, new DetectedObjectType[0]);
	}

	public int getPipelineIndex() {
		return pipelineIndex;
	}

	public boolean isUsingMT1() {
		return isUsingMT1;
	}

	public boolean isUsingMT2() {
		return isUsingMT2;
	}

	public boolean isNeuralDetecting() {
		return isNeuralDetecting;
	}

	public boolean isColorDetecting() {
		return isColorDetecting;
	}

	public Optional<DetectedObjectType> getDetectedObjectType(int index) {
		try {
			return Optional.of(detectedObjectTypes[index]);
		} catch (Exception e) {
			new Alert(Alert.AlertType.WARNING, "ObjectDetections/InvalidObjectID: " + index + "in pipeline " + name()).report();
			return Optional.empty();
		}
	}

}
