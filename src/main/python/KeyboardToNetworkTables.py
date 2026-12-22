
import importlib.util
import os
import subprocess
import sys
import time
import traceback
from pathlib import Path
from typing import Callable, Dict, List, Optional, Set

LOG_FILE_PATH = Path(__file__).resolve().parents[3] / "computerlogfiles" / "KeyboardToNetworkTables.txt"


def redirect_output_to_log_file_if_not_in_terminal() -> None:
    if sys.stdout is not None and sys.stdout.isatty():
        return

    LOG_FILE_PATH.parent.mkdir(exist_ok=True)
    log_file = open(LOG_FILE_PATH, "w", buffering=1, encoding="utf-8")
    sys.stdout = log_file
    sys.stderr = log_file


RELAUNCHED_ENVIRONMENT_VARIABLE = "KEYBOARD_SCRIPT_RELAUNCHED"
FALLBACK_PYTHON_VERSIONS = ["3.14", "3.13", "3.12", "3.11", "3.10"]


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
    if importlib.util.find_spec("ntcore") is not None or os.environ.get(RELAUNCHED_ENVIRONMENT_VARIABLE):
        return

    for version in FALLBACK_PYTHON_VERSIONS:
        python_command = ["py", f"-{version}"]
        if can_import(python_command, "ntcore"):
            environment = dict(os.environ, **{RELAUNCHED_ENVIRONMENT_VARIABLE: "1"})
            script_command = python_command + [str(Path(__file__).resolve())] + sys.argv[1:]
            sys.exit(subprocess.run(script_command, env=environment).returncode)


def install_pynput_if_missing() -> None:
    if importlib.util.find_spec("pynput") is not None:
        return

    print("pynput is missing, installing it...")
    subprocess.run(
        [sys.executable, "-m", "pip", "install", "pynput"],
        check=True,
    )


if __name__ == "__main__":
    relaunch_with_python_that_has_ntcore_if_needed()
    redirect_output_to_log_file_if_not_in_terminal()
    install_pynput_if_missing()


from ntcore import PubSubOptions
from pynput import keyboard

from NetworkTableManager import NetworkTableClient


Key = object
Publisher = object

CLIENT_NAME = "KeyboardToNetworkTables"
KEYS_TOPIC_PREFIX = "/Keyboard/Keys/"
HEARTBEAT_TOPIC_NAME = "/Keyboard/keyboardHeartbeat"
ENABLED_TOPIC_NAME = "/Keyboard/enabled"

NETWORK_TABLE_BOOLEAN_TYPE = "boolean"
BOOLEAN_PUBLISHER_OPTIONS = PubSubOptions(sendAll=True, periodic=0.02)

KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS = 0.05
PRINT_KEY_CHANGES = True


def build_virtual_key_to_key_name() -> Dict[int, str]:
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
        0x26: "up", 0x28: "down", 0x25: "left", 0x27: "right",
        0x24: "home", 0x23: "end", 0x21: "pageUp", 0x22: "pageDown",
        0x2D: "insert", 0x2E: "delete",
        0xA0: "leftShift", 0xA1: "rightShift", 0x10: "leftShift",
        0xA2: "leftCtrl", 0xA3: "rightCtrl", 0x11: "leftCtrl",
        0xA4: "leftAlt", 0xA5: "rightAlt", 0x12: "leftAlt",
        0x5B: "leftMeta", 0x5C: "rightMeta",
        0x14: "capsLock", 0x90: "numLock", 0x91: "scrollLock",
        0x1B: "escape", 0x0D: "enter", 0x09: "tab", 0x20: "space", 0x08: "backspace",
        0x2C: "printScreen", 0x13: "pause", 0x5D: "menu",
        0xC0: "grave", 0xBD: "minus", 0xBB: "equals", 0xDB: "leftBracket", 0xDD: "rightBracket",
        0xDC: "backslash", 0xBA: "semicolon", 0xDE: "apostrophe", 0xBC: "comma", 0xBE: "period",
        0xBF: "slash",
        0x6F: "numpadDivide", 0x6A: "numpadMultiply", 0x6D: "numpadSubtract",
        0x6B: "numpadAdd", 0x6E: "numpadDecimal",
    })

    return names


VIRTUAL_KEY_TO_KEY_NAME = build_virtual_key_to_key_name()
ALL_KEY_NAMES: List[str] = sorted(set(VIRTUAL_KEY_TO_KEY_NAME.values()))


def get_key_name(key: Key) -> Optional[str]:
    virtual_key = getattr(key, "vk", None)

    if virtual_key is None:
        virtual_key = getattr(getattr(key, "value", None), "vk", None)

    return VIRTUAL_KEY_TO_KEY_NAME.get(virtual_key)


def create_boolean_publisher(client: NetworkTableClient, topic_name: str) -> Publisher:
    return client.get_topic(topic_name).genericPublish(
        NETWORK_TABLE_BOOLEAN_TYPE,
        BOOLEAN_PUBLISHER_OPTIONS
    )


def create_key_publishers(client: NetworkTableClient) -> Dict[str, Publisher]:
    return {
        key_name: create_boolean_publisher(client, KEYS_TOPIC_PREFIX + key_name)
        for key_name in ALL_KEY_NAMES
    }


def release_all_keys(
        key_publishers: Dict[str, Publisher],
        pressed_key_names: Set[str]
) -> None:
    pressed_key_names.clear()

    for key_publisher in key_publishers.values():
        key_publisher.setBoolean(False)


def print_key_change(key_name: str, is_pressed: bool) -> None:
    if PRINT_KEY_CHANGES:
        print(f"{key_name} {'pressed' if is_pressed else 'released'}")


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
    keyboard_listener.stop()
    keyboard_listener.join()

    release_all_keys(key_publishers, pressed_key_names)
    heartbeat_publisher.setBoolean(False)
    network_table_instance.flush()


def track_keyboard_until_client_disconnect(
        client: NetworkTableClient,
        network_table_instance
) -> None:

    key_publishers = create_key_publishers(client)
    heartbeat_publisher = create_boolean_publisher(client, HEARTBEAT_TOPIC_NAME)

    enabled_subscriber = (
        network_table_instance
        .getBooleanTopic(ENABLED_TOPIC_NAME)
        .subscribe(False)
    )

    pressed_key_names: Set[str] = set()
    keyboard_listener = None
    heartbeat = False

    release_all_keys(key_publishers, pressed_key_names)
    heartbeat_publisher.setBoolean(False)
    network_table_instance.flush()

    print(f"Published {len(key_publishers)} key topics under {KEYS_TOPIC_PREFIX}")
    print("Waiting for keyboard to be enabled...")

    try:
        while client.is_connected():
            enabled = enabled_subscriber.get()

            if enabled:
                if keyboard_listener is None:
                    keyboard_listener = create_keyboard_listener(
                        key_publishers,
                        pressed_key_names,
                        network_table_instance.flush
                    )

                    keyboard_listener.start()
                    print("Keyboard enabled. Listening for key presses.")

                heartbeat = not heartbeat
                heartbeat_publisher.setBoolean(heartbeat)
                network_table_instance.flush()

            else:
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

            time.sleep(KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS)

    finally:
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
    if sys.platform != "win32":
        print("Warning: the key mapping uses Windows key codes, so keys may be wrong on this OS.")

    print(f"Connecting to {ip}...")
    client = NetworkTableClient(ip, CLIENT_NAME)

    try:
        network_table_instance = client.connect()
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
    if len(sys.argv) < 2:
        print("Missing IP address argument.")
        sys.exit(1)

    run_keyboard_tracking_client(sys.argv[1])
