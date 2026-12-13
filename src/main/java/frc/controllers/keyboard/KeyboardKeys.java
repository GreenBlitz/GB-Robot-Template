package frc.controllers.keyboard;

import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * Reads the raw state of every key from NetworkTables ("<keyboard path>/Keys/<topic name>").
 * Every key is a LoggedNetworkBoolean, so it's recorded in the AdvantageKit log and replays correctly.
 * Knows nothing about the heartbeat.
 */
public class KeyboardKeys {

    private static final String KEYS_PATH_NAME = "Keys";

    private final Map<KeyID, LoggedNetworkBoolean> keyInputs;

    public KeyboardKeys(String keyboardPath) {
        String keysPath = keyboardPath + "/" + KEYS_PATH_NAME;

        this.keyInputs = new EnumMap<>(KeyID.class);
        for (KeyID key : KeyID.values()) {
            keyInputs.put(key, new LoggedNetworkBoolean(keysPath + "/" + KeyTopicName.of(key), false));
        }
    }

    public boolean isDown(KeyID key) {
        return keyInputs.get(key).get();
    }

    public List<KeyID> getDownKeys() {
        List<KeyID> downKeys = new ArrayList<>();
        for (Map.Entry<KeyID, LoggedNetworkBoolean> entry : keyInputs.entrySet()) {
            if (entry.getValue().get()) {
                downKeys.add(entry.getKey());
            }
        }
        return downKeys;
    }

}