package frc.robot.vision.cameras.limelight.inputs;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class MTInputsAutoLogged extends MTInputs implements LoggableInputs, Cloneable {

	@Override
	public void toLog(LogTable table) {
		table.put("MtRawData", mtRawData);
		table.put("PrimaryTagPoseInCameraSpace", primaryTagPoseInCameraSpace);
		table.put("FrameIndex", frameIndex);
		table.put("FieldedTagCount", fieldedTagCount);
		table.put("RejectionFlags", rejectionFlags);
		table.put("ReportedStdDevs", reportedStdDevs);
		table.put("RawFiducials", rawFiducials);
	}

	@Override
	public void fromLog(LogTable table) {
		mtRawData = table.get("MtRawData", mtRawData);
		primaryTagPoseInCameraSpace = table.get("PrimaryTagPoseInCameraSpace", primaryTagPoseInCameraSpace);
		frameIndex = table.get("FrameIndex", frameIndex);
		fieldedTagCount = table.get("FieldedTagCount", fieldedTagCount);
		rejectionFlags = table.get("RejectionFlags", rejectionFlags);
		reportedStdDevs = table.get("ReportedStdDevs", reportedStdDevs);
		rawFiducials = table.get("RawFiducials", rawFiducials);
	}

	public MTInputsAutoLogged clone() {
		MTInputsAutoLogged copy = new MTInputsAutoLogged();
		copy.mtRawData = this.mtRawData;
		copy.primaryTagPoseInCameraSpace = this.primaryTagPoseInCameraSpace;
		copy.frameIndex = this.frameIndex;
		copy.fieldedTagCount = this.fieldedTagCount;
		copy.rejectionFlags = this.rejectionFlags;
		copy.reportedStdDevs = this.reportedStdDevs.clone();
		copy.rawFiducials = this.rawFiducials.clone();
		return copy;
	}

}
