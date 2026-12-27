
import importlib.util
import os
import subprocess
import sys
import time
import traceback
from pathlib import Path
from typing import Callable, Dict, List, Optional, Set

from ntcore import PubSubOptions
from pynput import keyboard

from NetworkTableManager import NetworkTableClient


LOG_FILE_PATH = (
    Path(__file__).resolve().parents[3]
    / "computerlogfiles"
    / "KeyboardToNetworkTables.txt"
)

RELAUNCHED_ENVIRONMENT_VARIABLE = "KEYBOARD_SCRIPT_RELAUNCHED"

CLIENT_NAME = "KeyboardToNetworkTables"
KEYS_TOPIC_PREFIX = "/Keyboard/Keys/"
HEARTBEAT_TOPIC_NAME = "/Keyboard/keyboardHeartbeat"
ENABLED_TOPIC_NAME = "/Keyboard/enabled"

NETWORK_TABLE_BOOLEAN_TYPE = "boolean"
KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS = 0.05
PRINT_KEY_CHANGES = True

BOOLEAN_PUBLISHER_OPTIONS = PubSubOptions(
    sendAll=True,
    periodic=0.02
)

Key = object
Publisher = object


def redirect_output_to_log_file_if_not_in_terminal() -> None:
    if sys.stdout is not None and sys.stdout.isatty():
        return

    LOG_FILE_PATH.parent.mkdir(parents=True, exist_ok=True)
    log_file = open(LOG_FILE_PATH, "w", buffering=1, encoding="utf-8")
    sys.stdout = log_file
    sys.stderr = log_file


def can_import(python_command: List[str], module_name: str) -> bool:
    try:
        result = subprocess.run(
            python_command + ["-c", f"import {module_name}"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        return result.returncode == 0
    except OSError:
        return False


def relaunch_with_python_that_has_ntcore_if_needed() -> None:
    if (
        importlib.util.find_spec("ntcore") is not None
        or os.environ.get(RELAUNCHED_ENVIRONMENT_VARIABLE)
    ):
        return

    python_commands = [
        [sys.executable],
        ["python3"],
    ]

    checked_commands = set()

    for python_command in python_commands:
        command_key = tuple(python_command)

        if command_key in checked_commands:
            continue

        checked_commands.add(command_key)

        if can_import(python_command, "ntcore"):
            environment = dict(
                os.environ,
                **{RELAUNCHED_ENVIRONMENT_VARIABLE: "1"}
            )

            script_command = (
                python_command
                + [str(Path(__file__).resolve())]
                + sys.argv[1:]
            )

            sys.exit(
                subprocess.run(
                    script_command,
                    env=environment
                ).returncode
            )


def install_dependencies_if_missing() -> None:
    dependencies = {
        "ntcore": "robotpy-ntcore",
        "pynput": "pynput",
    }

    for module_name, package_name in dependencies.items():
        if importlib.util.find_spec(module_name) is not None:
            continue

        print(f"{package_name} is missing. Installing...")

        subprocess.run(
            [
                sys.executable,
                "-m",
                "pip",
                "install",
                package_name,
            ],
            check=True,
        )

        print(f"Successfully installed {package_name}.")


if __name__ == "__main__":
    redirect_output_to_log_file_if_not_in_terminal()
    relaunch_with_python_that_has_ntcore_if_needed()
    install_dependencies_if_missing()


ALL_KEY_NAMES = [
    *list("abcdefghijklmnopqrstuvwxyz"),
    "zero", "one", "two", "three", "four",
    "five", "six", "seven", "eight", "nine",
    *[f"f{i}" for i in range(1, 13)],
    "up", "down", "left", "right",
    "home", "end", "pageUp", "pageDown",
    "insert", "delete",
    "leftShift", "rightShift",
    "leftCtrl", "rightCtrl",
    "leftAlt", "rightAlt",
    "leftMeta", "rightMeta",
    "capsLock", "numLock", "scrollLock",
    "escape", "enter", "tab", "space", "backspace",
    "printScreen", "pause", "menu",
    "grave", "minus", "equals",
    "leftBracket", "rightBracket", "backslash",
    "semicolon", "apostrophe", "comma", "period", "slash",
    *[f"numpad{i}" for i in range(10)],
    "numpadDivide", "numpadMultiply",
    "numpadSubtract", "numpadAdd", "numpadDecimal",
]


def build_special_key_mapping() -> Dict:
    mapping = {}

    special_keys = {
        "space": "space",
        "enter": "enter",
        "tab": "tab",
        "backspace": "backspace",
        "esc": "escape",
        "shift": "leftShift",
        "shift_r": "rightShift",
        "ctrl": "leftCtrl",
        "ctrl_r": "rightCtrl",
        "alt": "leftAlt",
        "alt_r": "rightAlt",
        "cmd": "leftMeta",
        "cmd_r": "rightMeta",
        "up": "up",
        "down": "down",
        "left": "left",
        "right": "right",
        "home": "home",
        "end": "end",
        "page_up": "pageUp",
        "page_down": "pageDown",
        "insert": "insert",
        "delete": "delete",
        "caps_lock": "capsLock",
        "num_lock": "numLock",
        "scroll_lock": "scrollLock",
        "print_screen": "printScreen",
        "pause": "pause",
        "menu": "menu",
    }

    for pynput_name, key_name in special_keys.items():
        pynput_key = getattr(keyboard.Key, pynput_name, None)
        if pynput_key is not None:
            mapping[pynput_key] = key_name

    for i in range(1, 13):
        pynput_key = getattr(keyboard.Key, f"f{i}", None)
        if pynput_key is not None:
            mapping[pynput_key] = f"f{i}"

    return mapping


SPECIAL_KEY_MAPPING = build_special_key_mapping()

# Linux/X11 keypad keysyms.
NUMPAD_VK_MAPPING = {
    0xFFB0: "numpad0",
    0xFFB1: "numpad1",
    0xFFB2: "numpad2",
    0xFFB3: "numpad3",
    0xFFB4: "numpad4",
    0xFFB5: "numpad5",
    0xFFB6: "numpad6",
    0xFFB7: "numpad7",
    0xFFB8: "numpad8",
    0xFFB9: "numpad9",
    0xFFAA: "numpadMultiply",
    0xFFAB: "numpadAdd",
    0xFFAD: "numpadSubtract",
    0xFFAE: "numpadDecimal",
    0xFFAF: "numpadDivide",
}

# Keep numpad keys distinct from the regular number-row keys on Linux/X11.
if sys.platform.startswith("linux"):
    try:
        from pynput.keyboard import _xorg

        keypad_keys = getattr(_xorg.Listener, "_KEYPAD_KEYS", None)

        if keypad_keys is not None:
            for keysym in NUMPAD_VK_MAPPING:
                keypad_keys[keysym] = _xorg.KeyCode.from_vk(keysym)

    except (ImportError, AttributeError):
        print("WARNING: Linux numpad mapping could not be configured.")


CHARACTER_MAPPING = {
    letter: letter for letter in "abcdefghijklmnopqrstuvwxyz"
}

CHARACTER_MAPPING.update(dict(zip(
    "0123456789",
    [
        "zero", "one", "two", "three", "four",
        "five", "six", "seven", "eight", "nine"
    ]
)))

CHARACTER_MAPPING.update({
    "`": "grave", "~": "grave",
    "-": "minus", "_": "minus",
    "=": "equals", "+": "equals",
    "[": "leftBracket", "{": "leftBracket",
    "]": "rightBracket", "}": "rightBracket",
    "\\": "backslash", "|": "backslash",
    ";": "semicolon", ":": "semicolon",
    "'": "apostrophe", '"': "apostrophe",
    ",": "comma", "<": "comma",
    ".": "period", ">": "period",
    "/": "slash", "?": "slash",
})


def get_key_name(key: Key) -> Optional[str]:
    virtual_key = getattr(key, "vk", None)

    if virtual_key in NUMPAD_VK_MAPPING:
        return NUMPAD_VK_MAPPING[virtual_key]

    if key in SPECIAL_KEY_MAPPING:
        return SPECIAL_KEY_MAPPING[key]

    character = getattr(key, "char", None)
    if character is not None:
        return CHARACTER_MAPPING.get(character.lower())

    return None


def create_boolean_publisher(
    client: NetworkTableClient,
    topic_name: str
) -> Publisher:
    return client.get_topic(topic_name).genericPublish(
        NETWORK_TABLE_BOOLEAN_TYPE,
        BOOLEAN_PUBLISHER_OPTIONS
    )


def create_key_publishers(
    client: NetworkTableClient
) -> Dict[str, Publisher]:
    return {
        key_name: create_boolean_publisher(
            client,
            KEYS_TOPIC_PREFIX + key_name
        )
        for key_name in ALL_KEY_NAMES
    }


def release_all_keys(
    key_publishers: Dict[str, Publisher],
    pressed_key_names: Set[str]
) -> None:
    pressed_key_names.clear()

    for publisher in key_publishers.values():
        publisher.setBoolean(False)


def print_key_change(key_name: str, is_pressed: bool) -> None:
    if PRINT_KEY_CHANGES:
        print(
            f"{key_name} "
            f"{'pressed' if is_pressed else 'released'}"
        )


def get_key_state_updater(
    key_publishers: Dict[str, Publisher],
    pressed_key_names: Set[str],
    flush_network_tables: Callable,
    is_pressed: bool
) -> Callable:

    def update_key_state(key: Key) -> None:
        try:
            key_name = get_key_name(key)
            if key_name is None:
                return

            if is_pressed and key_name not in pressed_key_names:
                pressed_key_names.add(key_name)
                key_publishers[key_name].setBoolean(True)
                flush_network_tables()
                print_key_change(key_name, True)

            elif not is_pressed and key_name in pressed_key_names:
                pressed_key_names.discard(key_name)
                key_publishers[key_name].setBoolean(False)
                flush_network_tables()
                print_key_change(key_name, False)

        except Exception:
            traceback.print_exc()

    return update_key_state


def create_keyboard_listener(
    key_publishers: Dict[str, Publisher],
    pressed_key_names: Set[str],
    flush_network_tables: Callable
) -> keyboard.Listener:

    return keyboard.Listener(
        on_press=get_key_state_updater(
            key_publishers,
            pressed_key_names,
            flush_network_tables,
            True
        ),
        on_release=get_key_state_updater(
            key_publishers,
            pressed_key_names,
            flush_network_tables,
            False
        ),
    )


def stop_keyboard_listener(
    keyboard_listener: keyboard.Listener,
    key_publishers: Dict[str, Publisher],
    pressed_key_names: Set[str],
    heartbeat_publisher: Publisher,
    network_table_instance
) -> None:

    try:
        keyboard_listener.stop()
        keyboard_listener.join()
    finally:
        release_all_keys(key_publishers, pressed_key_names)
        heartbeat_publisher.setBoolean(False)
        network_table_instance.flush()


def track_keyboard_until_client_disconnect(
    client: NetworkTableClient,
    network_table_instance
) -> None:

    key_publishers = create_key_publishers(client)
    heartbeat_publisher = create_boolean_publisher(
        client,
        HEARTBEAT_TOPIC_NAME
    )

    enabled_subscriber = (
        network_table_instance
        .getBooleanTopic(ENABLED_TOPIC_NAME)
        .subscribe(False)
    )

    pressed_key_names: Set[str] = set()
    keyboard_listener = None
    heartbeat = False
    listener_failed = False
    was_connected = True

    release_all_keys(key_publishers, pressed_key_names)
    heartbeat_publisher.setBoolean(False)
    network_table_instance.flush()

    print(f"Published {len(key_publishers)} key topics.")
    print("Waiting for keyboard to be enabled...")

    try:
        while True:
            if not client.is_connected():
                if was_connected:
                    print("NetworkTables disconnected.")

                    if keyboard_listener is not None:
                        try:
                            stop_keyboard_listener(
                                keyboard_listener,
                                key_publishers,
                                pressed_key_names,
                                heartbeat_publisher,
                                network_table_instance
                            )
                        except Exception:
                            traceback.print_exc()

                        keyboard_listener = None
                    else:
                        release_all_keys(
                            key_publishers,
                            pressed_key_names
                        )
                        heartbeat_publisher.setBoolean(False)

                    heartbeat = False
                    was_connected = False

                time.sleep(KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS)
                continue

            if not was_connected:
                print("NetworkTables reconnected.")
                release_all_keys(key_publishers, pressed_key_names)
                heartbeat_publisher.setBoolean(False)
                network_table_instance.flush()
                heartbeat = False
                was_connected = True

            enabled = enabled_subscriber.get()

            if not enabled:
                if keyboard_listener is not None:
                    stop_keyboard_listener(
                        keyboard_listener,
                        key_publishers,
                        pressed_key_names,
                        heartbeat_publisher,
                        network_table_instance
                    )
                    keyboard_listener = None
                    heartbeat = False
                    print("Keyboard disabled.")

                listener_failed = False

            elif listener_failed:
                heartbeat = False
                heartbeat_publisher.setBoolean(False)
                network_table_instance.flush()

            elif keyboard_listener is None:
                keyboard_listener = create_keyboard_listener(
                    key_publishers,
                    pressed_key_names,
                    network_table_instance.flush
                )
                keyboard_listener.start()
                print("Keyboard enabled.")

            elif not keyboard_listener.is_alive():
                print(
                    "ERROR: Keyboard listener stopped unexpectedly. "
                    "Keyboard input is being disabled."
                )

                listener_failed = True
                stop_keyboard_listener(
                    keyboard_listener,
                    key_publishers,
                    pressed_key_names,
                    heartbeat_publisher,
                    network_table_instance
                )
                keyboard_listener = None
                heartbeat = False

                print(
                    "Keyboard listener failure detected. "
                    "Disable and re-enable keyboard input to retry."
                )

            else:
                heartbeat = not heartbeat
                heartbeat_publisher.setBoolean(heartbeat)
                network_table_instance.flush()

            time.sleep(KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS)

    finally:
        print("Stopping keyboard tracking...")

        if keyboard_listener is not None:
            stop_keyboard_listener(
                keyboard_listener,
                key_publishers,
                pressed_key_names,
                heartbeat_publisher,
                network_table_instance
            )
        else:
            release_all_keys(key_publishers, pressed_key_names)
            heartbeat_publisher.setBoolean(False)
            network_table_instance.flush()


def run_keyboard_tracking_client(ip: str) -> None:
    print(f"Connecting to {ip}...")

    client = NetworkTableClient(ip, CLIENT_NAME)

    try:
        network_table_instance = client.connect()
    except TimeoutError:
        print(
            f"Couldn't connect to {ip}. "
            "Is the simulator or robot running, and is the address correct?"
        )
        return

    try:
        track_keyboard_until_client_disconnect(
            client,
            network_table_instance
        )
    except KeyboardInterrupt:
        pass
    finally:
        client.terminate()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Missing IP address argument.")
        sys.exit(1)

    run_keyboard_tracking_client(sys.argv[1])