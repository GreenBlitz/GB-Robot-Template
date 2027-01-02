package frc.robot.vision.cameras.limelight.inputs;

import frc.robot.hardware.ConnectedInput;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class LimelightHardwareInputs extends ConnectedInput {

	public double temperatureCelsius = 0.0;

	// Keep the complete exposure and its NetworkTables timestamp together for replay.
	public byte[] rawFrame = new byte[0];
	public long receiveTimestampNanos = 0;

}
