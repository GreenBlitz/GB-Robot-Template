import sys
import time
import traceback
from typing import Callable, Dict, List, Optional, Set

from pynput import keyboard

from NetworkTableManager import NetworkTableClient

Key = object
Publisher = object

CLIENT_NAME = "KeyboardToNetworkTables"
# The leading "/" matches the names the robot side reads (getTable("Keyboard") is "/Keyboard").
KEYS_TOPIC_PREFIX = "/Keyboard/Keys/"
HEARTBEAT_TOPIC_NAME = "/Keyboard/heartbeat"
BOOLEAN_TOPIC_TYPE = "boolean"

KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS = 0.05
PRINT_KEY_CHANGES = True


def build_virtual_key_to_key_name() -> Dict[int, str]:
    # Windows virtual-key code -> NetworkTables key name (camelCase).
    names = {}

    for offset, letter in enumerate("abcdefghijklmnopqrstuvwxyz"):
        names[0x41 + offset] = letter

    digits = ["zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine"]
    for offset, digit in enumerate(digits):
        names[0x30 + offset] = digit

    for offset in range(12):
        names[0x70 + offset] = f"f{offset + 1}"

    for offset in range(10):
        names[0x60 + offset] = f"numpad{offset}"

    names.update({
        # Arrows and navigation
        0x26: "up", 0x28: "down", 0x25: "left", 0x27: "right",
        0x24: "home", 0x23: "end", 0x21: "pageUp", 0x22: "pageDown",
        0x2D: "insert", 0x2E: "delete",
        # Modifiers and locks (0x10-0x12 are the generic versions with no left/right)
        0xA0: "leftShift", 0xA1: "rightShift", 0x10: "leftShift",
        0xA2: "leftCtrl", 0xA3: "rightCtrl", 0x11: "leftCtrl",
        0xA4: "leftAlt", 0xA5: "rightAlt", 0x12: "leftAlt",
        0x5B: "leftMeta", 0x5C: "rightMeta",
        0x14: "capsLock", 0x90: "numLock", 0x91: "scrollLock",
        # Whitespace and control keys
        0x1B: "escape", 0x0D: "enter", 0x09: "tab", 0x20: "space", 0x08: "backspace",
        0x2C: "printScreen", 0x13: "pause", 0x5D: "menu",
        # Punctuation
        0xC0: "grave", 0xBD: "minus", 0xBB: "equals", 0xDB: "leftBracket", 0xDD: "rightBracket",
        0xDC: "backslash", 0xBA: "semicolon", 0xDE: "apostrophe", 0xBC: "comma", 0xBE: "period",
        0xBF: "slash",
        # Numpad operators
        0x6F: "numpadDivide", 0x6A: "numpadMultiply", 0x6D: "numpadSubtract",
        0x6B: "numpadAdd", 0x6E: "numpadDecimal",
    })
    return names


VIRTUAL_KEY_TO_KEY_NAME = build_virtual_key_to_key_name()

# numpadEnter sends the same virtual-key code as enter, so it can't be detected.
# It is still published (always false) so the robot has a value for every KeyID.
ALL_KEY_NAMES: List[str] = sorted(set(VIRTUAL_KEY_TO_KEY_NAME.values()) | {"numpadEnter"})


def get_key_name(key: Key) -> Optional[str]:
    virtual_key = getattr(key, "vk", None)  # KeyCode: letters, digits, punctuation...
    if virtual_key is None:
        virtual_key = getattr(getattr(key, "value", None), "vk", None)  # Key.space, Key.shift...
    return VIRTUAL_KEY_TO_KEY_NAME.get(virtual_key)


def create_boolean_publisher(client: NetworkTableClient, topic_name: str) -> Publisher:
    return client.get_topic(topic_name).genericPublish(BOOLEAN_TOPIC_TYPE)


def create_key_publishers(client: NetworkTableClient) -> Dict[str, Publisher]:
    # The publishers must be kept alive, otherwise their topics disappear.
    return {key_name: create_boolean_publisher(client, KEYS_TOPIC_PREFIX + key_name) for key_name in ALL_KEY_NAMES}


def release_all_keys(key_publishers: Dict[str, Publisher], pressed_key_names: Set[str]) -> None:
    pressed_key_names.clear()
    for key_publisher in key_publishers.values():
        key_publisher.setBoolean(False)


def print_key_change(key_name: str, is_pressed: bool) -> None:
    if PRINT_KEY_CHANGES:
        print(f"{key_name} {'pressed' if is_pressed else 'released'}")


def get_key_state_updater(
        key_publishers: Dict[str, Publisher],
        pressed_key_names: Set[str],
        is_pressed: bool
) -> Callable:
    # Function to update the publisher based on the key's name and its state (pressed or not).
    def update_key_state(key: Key) -> None:
        try:
            key_name = get_key_name(key)  # Store the result to avoid repeated calls.
            if key_name is None:
                return

            # The OS repeats press events while a key is held, so only send real changes.
            if is_pressed and key_name not in pressed_key_names:
                pressed_key_names.add(key_name)
                key_publishers[key_name].setBoolean(True)
                print_key_change(key_name, True)
            elif not is_pressed and key_name in pressed_key_names:
                pressed_key_names.discard(key_name)
                key_publishers[key_name].setBoolean(False)
                print_key_change(key_name, False)
        except Exception:
            traceback.print_exc()  # An exception in a listener callback would otherwise vanish silently.
    return update_key_state


def create_keyboard_listener(
        key_publishers: Dict[str, Publisher],
        pressed_key_names: Set[str]
) -> keyboard.Listener:
    return keyboard.Listener(
        on_press=get_key_state_updater(key_publishers, pressed_key_names, True),
        on_release=get_key_state_updater(key_publishers, pressed_key_names, False),
    )


def keep_heartbeat_until_client_disconnect(client: NetworkTableClient, heartbeat_publisher: Publisher) -> None:
    # The robot treats the keyboard as disconnected when the heartbeat stops changing.
    heartbeat = False
    while client.is_connected():
        heartbeat = not heartbeat
        heartbeat_publisher.setBoolean(heartbeat)
        time.sleep(KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS)


def track_keyboard_until_client_disconnect(client: NetworkTableClient, network_table_instance) -> None:
    key_publishers = create_key_publishers(client)
    heartbeat_publisher = create_boolean_publisher(client, HEARTBEAT_TOPIC_NAME)
    pressed_key_names: Set[str] = set()

    release_all_keys(key_publishers, pressed_key_names)
    network_table_instance.flush()  # Send the initial values now, so every key shows up right away.
    print(f"Published {len(key_publishers)} key topics as booleans under {KEYS_TOPIC_PREFIX}")
    keyboard_listener = create_keyboard_listener(key_publishers, pressed_key_names)
    keyboard_listener.start()
    print("Listening to the keyboard. Press Ctrl+C to stop.")
    try:
        keep_heartbeat_until_client_disconnect(client, heartbeat_publisher)
    finally:
        keyboard_listener.stop()
        release_all_keys(key_publishers, pressed_key_names)  # Don't leave keys stuck as pressed on the robot.
        network_table_instance.flush()  # Send the writes before the client is terminated.


def run_keyboard_tracking_client(ip: str) -> None:
    if sys.platform != "win32":
        print("Warning: the key mapping uses Windows key codes, so keys may be wrong on this OS.")

    print(f"Connecting to {ip}...")
    client = NetworkTableClient(ip, CLIENT_NAME)
    try:
        network_table_instance = client.connect()  # Blocks until connected, and gives up after 30 seconds.
    except TimeoutError:
        print(f"Couldn't connect to {ip}. Is the simulator (or robot) running, and is the address right?")
        return

    try:
        track_keyboard_until_client_disconnect(client, network_table_instance)
    except KeyboardInterrupt:
        pass
    finally:
        client.terminate()


if __name__ == "__main__":
    run_keyboard_tracking_client(sys.argv[1])