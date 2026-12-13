package frc.controllers.keyboard;

import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

/**
 * Tells whether the keyboard script is still alive. The script flips "heartbeat" every 50ms, so if it
 * stops changing the script closed or the connection dropped.
 */
public class KeyboardHeartbeat {

    private static final String HEARTBEAT_NAME = "heartbeat";
    private static final double TIMEOUT_SECONDS = 0.5;

    private final LoggedNetworkBoolean heartbeatInput;

    private boolean lastHeartbeat;
    private double lastChangeSeconds;

    public KeyboardHeartbeat(String keyboardPath) {
        this.heartbeatInput = new LoggedNetworkBoolean(keyboardPath + "/" + HEARTBEAT_NAME, false);
        this.lastHeartbeat = false;
        this.lastChangeSeconds = Double.NEGATIVE_INFINITY; // Dead until the first change is seen.
    }

    public boolean isAlive() {
        boolean currentHeartbeat = heartbeatInput.get();
        double now = Timer.getFPGATimestamp();

        if (currentHeartbeat != lastHeartbeat) {
            lastHeartbeat = currentHeartbeat;
            lastChangeSeconds = now;
        }
        return now - lastChangeSeconds <= TIMEOUT_SECONDS;
    }

}