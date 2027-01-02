package frc.robot.vision.cameras.limelight.inputs;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class ColorDetectionInputsAutoLogged extends ColorDetectionInputs implements LoggableInputs, Cloneable {

	@Override
	public void toLog(LogTable table) {
		table.put("Target2dValues", target2dValues);
		table.put("HasTargetGeometry", target2dValues.hasTargetGeometry());
		table.put("RawTargets", rawTargets);
		table.put("FrameIndex", frameIndex);
	}

	@Override
	public void fromLog(LogTable table) {
		target2dValues = table.get("Target2dValues", target2dValues);
		rawTargets = table.get("RawTargets", rawTargets);
		frameIndex = table.get("FrameIndex", frameIndex);
	}

	public ColorDetectionInputsAutoLogged clone() {
		ColorDetectionInputsAutoLogged copy = new ColorDetectionInputsAutoLogged();
		copy.target2dValues = this.target2dValues;
		copy.rawTargets = this.rawTargets.clone();
		copy.frameIndex = this.frameIndex;
		return copy;
	}

}
