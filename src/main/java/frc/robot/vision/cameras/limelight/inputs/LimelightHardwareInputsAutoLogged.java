package frc.robot.vision.cameras.limelight.inputs;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class LimelightHardwareInputsAutoLogged extends LimelightHardwareInputs implements LoggableInputs, Cloneable {

	@Override
	public void toLog(LogTable table) {
		table.put("TemperatureCelsius", temperatureCelsius);
		table.put("Connected", connected);
		table.put("RawFrame", rawFrame);
		table.put("ReceiveTimestampNanos", receiveTimestampNanos);
	}

	@Override
	public void fromLog(LogTable table) {
		temperatureCelsius = table.get("TemperatureCelsius", temperatureCelsius);
		connected = table.get("Connected", connected);
		rawFrame = table.get("RawFrame", rawFrame);
		receiveTimestampNanos = table.get("ReceiveTimestampNanos", receiveTimestampNanos);
	}

	public LimelightHardwareInputsAutoLogged clone() {
		LimelightHardwareInputsAutoLogged copy = new LimelightHardwareInputsAutoLogged();
		copy.temperatureCelsius = this.temperatureCelsius;
		copy.connected = this.connected;
		copy.rawFrame = this.rawFrame.clone();
		copy.receiveTimestampNanos = this.receiveTimestampNanos;
		return copy;
	}

}
