import importlib.util
import os
import shutil
import subprocess
import sys
import time
import traceback
import venv
from pathlib import Path
from typing import Callable, Dict, Optional, Set


PROJECT_ROOT = Path(__file__).resolve().parents[3]
VENV_PATH = PROJECT_ROOT / ".venv"

if os.name == "nt":
    VENV_PYTHON = VENV_PATH / "Scripts" / "python.exe"
else:
    VENV_PYTHON = VENV_PATH / "bin" / "python"

LOG_FILE_PATH = (
    PROJECT_ROOT
    / "computerlogfiles"
    / "KeyboardToNetworkTables.txt"
)

REQUIRED_PYTHON = (3, 13)
REQUIRED_PYTHON_NAME = "3.13"

CLIENT_NAME = "KeyboardToNetworkTables"
KEYS_TOPIC_PREFIX = "/Keyboard/Keys/"
HEARTBEAT_TOPIC_NAME = "/Keyboard/keyboardHeartbeat"
ENABLED_TOPIC_NAME = "/Keyboard/enabled"

NETWORK_TABLE_BOOLEAN_TYPE = "boolean"
KEYBOARD_EVENT_CHECKING_COOLDOWN_SECONDS = 0.05
PRINT_KEY_CHANGES = True


def redirect_output_to_log_file_if_not_in_terminal() -> None:
    if sys.stdout is not None and sys.stdout.isatty():
        return

    LOG_FILE_PATH.parent.mkdir(parents=True, exist_ok=True)
    log_file = open(LOG_FILE_PATH, "w", buffering=1, encoding="utf-8")
    sys.stdout = log_file
    sys.stderr = log_file


def is_venv_python_version_correct() -> bool:
    if not VENV_PYTHON.exists():
        return False

    version_check = (
        f"import sys; sys.exit(sys.version_info[:2] != {REQUIRED_PYTHON})"
    )
    return subprocess.run([str(VENV_PYTHON), "-c", version_check]).returncode == 0


def create_venv_if_needed() -> None:
    if is_venv_python_version_correct():
        return

    if VENV_PATH.exists():
        print("Removing old virtual environment...")
        shutil.rmtree(VENV_PATH)

    print(f"Creating Python {REQUIRED_PYTHON_NAME} virtual environment...")

    if sys.version_info[:2] == REQUIRED_PYTHON:
        venv.create(VENV_PATH, with_pip=True)
        return

    if os.name == "nt":
        # Fails harmlessly on the old launcher or if already installed
        subprocess.run(["py", "install", REQUIRED_PYTHON_NAME])
        python_command = ["py", f"-{REQUIRED_PYTHON_NAME}"]
    else:
        python_command = [f"python{REQUIRED_PYTHON_NAME}"]

    try:
        subprocess.run(
            python_command + ["-m", "venv", str(VENV_PATH)],
            check=True
        )
    except (OSError, subprocess.CalledProcessError):
        print(
            f"ERROR: Couldn't create the environment. "
            f"Install Python {REQUIRED_PYTHON_NAME} and run again."
        )
        sys.exit(1)


def setup_python_environment() -> None:
    if sys.prefix == sys.base_prefix:
        create_venv_if_needed()

        print("Starting keyboard script with virtual environment...")
        sys.stdout.flush()

        result = subprocess.run(
            [str(VENV_PYTHON), str(Path(__file__).resolve())] + sys.argv[1:]
        )
        sys.exit(result.returncode)

    dependencies = {
        "ntcore": "pyntcore>=2026,<2027",
        "pynput": "pynput",
    }

    missing_packages = [
        package_name
        for module_name, package_name in dependencies.items()
        if importlib.util.find_spec(module_name) is None
    ]

    if missing_packages:
        print(f"Installing missing dependencies: {missing_packages}")

        subprocess.run(
            [
                sys.executable,
                "-m",
                "pip",
                "install",
                "--only-binary=pyntcore",
                *missing_packages,
            ],
            check=True,
        )

    print("Python dependencies are ready.")


redirect_output_to_log_file_if_not_in_terminal()
setup_python_environment()


from ntcore import PubSubOptions
from pynput import keyboard

from NetworkTableManager import NetworkTableClient


BOOLEAN_PUBLISHER_OPTIONS = PubSubOptions(
    sendAll=True,
    periodic=0.02
)

Key = object
Publisher = object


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

        if network_table_instance.isConnected():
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
    was_connected = client.is_connected()
    listener_failed = False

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
                        pressed_key_names.clear()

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

            if network_table_instance.isConnected():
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