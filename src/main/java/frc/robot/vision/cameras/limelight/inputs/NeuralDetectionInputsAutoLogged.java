package frc.robot.vision.cameras.limelight.inputs;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class NeuralDetectionInputsAutoLogged extends NeuralDetectionInputs implements LoggableInputs, Cloneable {

	@Override
	public void toLog(LogTable table) {
		table.put("Target2dValues", target2dValues);
		table.put("HasTargetGeometry", target2dValues.hasTargetGeometry());
		table.put("RawDetections", rawDetections);
		table.put("FrameIndex", frameIndex);
		table.put("Confidences", confidences);
		table.put("TrackIds", trackIds);
		table.put("ClassNames", classNames);
	}

	@Override
	public void fromLog(LogTable table) {
		target2dValues = table.get("Target2dValues", target2dValues);
		rawDetections = table.get("RawDetections", rawDetections);
		frameIndex = table.get("FrameIndex", frameIndex);
		confidences = table.get("Confidences", confidences);
		trackIds = table.get("TrackIds", trackIds);
		classNames = table.get("ClassNames", classNames);
	}

	public NeuralDetectionInputsAutoLogged clone() {
		NeuralDetectionInputsAutoLogged copy = new NeuralDetectionInputsAutoLogged();
		copy.target2dValues = this.target2dValues;
		copy.rawDetections = this.rawDetections.clone();
		copy.frameIndex = this.frameIndex;
		copy.confidences = this.confidences.clone();
		copy.trackIds = this.trackIds.clone();
		copy.classNames = this.classNames.clone();
		return copy;
	}

}
