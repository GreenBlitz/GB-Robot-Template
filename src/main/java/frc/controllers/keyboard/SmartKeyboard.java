package frc.controllers.keyboard;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.util.Collections;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * A keyboard that is read over NetworkTables, used the same way as a joystick.
 * The key states are published by keyboard_to_networktables.py. If that script stops, every key reads as released.
 */
public class SmartKeyboard {

    private static final String DEFAULT_TABLE_NAME = "Keyboard";

    private final KeyboardHeartbeat heartbeat;
    private final KeyboardKeys keys;
    private final Map<KeyID, Trigger> keyTriggers;

    public SmartKeyboard() {
        this(DEFAULT_TABLE_NAME);
    }

    public SmartKeyboard(String tableName) {
        String keyboardPath = "/" + tableName;

        this.heartbeat = new KeyboardHeartbeat(keyboardPath);
        this.keys = new KeyboardKeys(keyboardPath);
        this.keyTriggers = new EnumMap<>(KeyID.class);
    }

    public boolean isConnected() {
        return heartbeat.isAlive();
    }

    public boolean isPressed(KeyID key) {
        return isConnected() && keys.isDown(key);
    }

    public boolean isAnyKeyPressed() {
        return !getPressedKeys().isEmpty();
    }

    public List<KeyID> getPressedKeys() {
        if (!isConnected()) {
            return Collections.emptyList();
        }
        return keys.getDownKeys();
    }

    /**
     * Two keys as one axis, like a joystick axis but digital.
     *
     * @return -1 if only negative is held, 1 if only positive is held, otherwise 0
     */
    public double getAxisValue(KeyID negative, KeyID positive) {
        double value = 0;
        if (isPressed(negative)) {
            value -= 1;
        }
        if (isPressed(positive)) {
            value += 1;
        }
        return value;
    }

    public Trigger getKey(KeyID key) {
        return keyTriggers.computeIfAbsent(key, k -> new Trigger(() -> isPressed(k)));
    }

    /** Runs the command once each time the key is pressed. */
    public Trigger onTrue(KeyID key, Command command) {
        return getKey(key).onTrue(command);
    }

    /** Runs the command while the key is held, and cancels it when the key is released. */
    public Trigger whileTrue(KeyID key, Command command) {
        return getKey(key).whileTrue(command);
    }

}