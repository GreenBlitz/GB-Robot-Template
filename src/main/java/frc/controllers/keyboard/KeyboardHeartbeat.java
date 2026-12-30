package frc.controllers.keyboard;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

public class KeyboardHeartbeat {

	private static final String HEARTBEAT_NAME = "keyboardHeartbeat";
	private static final double TIMEOUT_SECONDS = 0.5;

	private final LoggedNetworkBoolean heartbeatInput;

	private boolean lastHeartbeat;
	private double lastChangeSeconds;

	public KeyboardHeartbeat(String keyboardPath) {
		this.heartbeatInput = new LoggedNetworkBoolean(keyboardPath + "/" + HEARTBEAT_NAME, false);
		this.lastHeartbeat = false;
		this.lastChangeSeconds = Double.NEGATIVE_INFINITY;
	}

	public void periodic() {
		boolean currentHeartbeat = heartbeatInput.get();

		if (currentHeartbeat != lastHeartbeat) {
			lastHeartbeat = currentHeartbeat;
			lastChangeSeconds = Timer.getFPGATimestamp();
		}
	}

	public boolean isAlive() {
		return Timer.getFPGATimestamp() - lastChangeSeconds <= TIMEOUT_SECONDS;
	}

}
