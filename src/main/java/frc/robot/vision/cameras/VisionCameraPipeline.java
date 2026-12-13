package frc.robot.vision.cameras;

import frc.robot.vision.DetectedObjectType;
import frc.utils.alerts.Alert;

import java.util.Optional;


public enum VisionCameraPipeline {

	APRIL_TAG(0, true),
	NEURAL_DETECTION(1, false, true, false, new DetectedObjectType[0]),
	COLOR_DETECTION(2, false, false, true, new DetectedObjectType[0]);

	private final int pipelineIndex;
	private final boolean isUsingTags;
	private final boolean isNeuralDetecting;
	private final boolean isColorDetecting;
	private final DetectedObjectType[] detectedObjectTypes;

	VisionCameraPipeline(
		int pipelineIndex,
		boolean isUsingTags,
		boolean isNeuralDetecting,
		boolean isColorDetecting,
		DetectedObjectType[] detectedObjectTypes
	) {
		this.pipelineIndex = pipelineIndex;
		this.isUsingTags = isUsingTags;
		this.isNeuralDetecting = isNeuralDetecting;
		this.isColorDetecting = isColorDetecting;
		this.detectedObjectTypes = detectedObjectTypes;
	}

	VisionCameraPipeline(int pipelineIndex, boolean isUsingTags) {
		this(pipelineIndex, isUsingTags, false, false, new DetectedObjectType[0]);
	}

	public int getPipelineIndex() {
		return pipelineIndex;
	}

	public boolean isUsingTags() {
		return isUsingTags;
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
