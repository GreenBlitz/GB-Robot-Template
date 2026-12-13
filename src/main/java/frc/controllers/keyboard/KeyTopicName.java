package frc.controllers.keyboard;


import java.util.Locale;

/**
 * Converts a KeyID to the name of its NetworkTables topic (LEFT_SHIFT -> leftShift, NUMPAD_0 -> numpad0).
 * Must match the names in keyboard_to_networktables.py.
 */
public final class KeyTopicName {

    private KeyTopicName() {
    }

    public static String of(KeyID key) {
        String[] words = key.name().toLowerCase(Locale.ROOT).split("_");

        StringBuilder topicName = new StringBuilder(words[0]);
        for (int i = 1; i < words.length; i++) {
            topicName.append(Character.toUpperCase(words[i].charAt(0))).append(words[i].substring(1));
        }
        return topicName.toString();
    }

}