from __future__ import annotations

import importlib.util
import os
import shutil
import subprocess
import sys
import time
import traceback
import uuid
import venv
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[3]
VENV_PATH = PROJECT_ROOT / ".keyboard-venv"
VENV_PYTHON = VENV_PATH / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
LOG_DIR = PROJECT_ROOT / "computerlogfiles"
LOG_FILE = LOG_DIR / "KeyboardToNetworkTables.txt"
INSTANCE_FILE = LOG_DIR / "KeyboardToNetworkTables.instance"
LOCK_FILE = LOG_DIR / "KeyboardToNetworkTables.lock"

REQUIRED_PYTHON = (3, 13)
CLIENT_NAME = "KeyboardToNetworkTables"
KEYS_PREFIX = "/Keyboard/Keys/"
HEARTBEAT_TOPIC = "/Keyboard/keyboardHeartbeat"
ENABLED_TOPIC = "/Keyboard/enabled"
COOLDOWN = 0.05
HANDOFF_TIMEOUT = 5.0
PRINT_KEY_CHANGES = True


def redirect_logs() -> None:
    if sys.stdout is not None and sys.stdout.isatty():
        return
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    sys.stdout = sys.stderr = open(LOG_FILE, "w", buffering=1, encoding="utf-8")


def setup_venv() -> None:
    if sys.prefix == sys.base_prefix:
        check = f"import sys; sys.exit(sys.version_info[:2] != {REQUIRED_PYTHON})"
        if not (VENV_PYTHON.exists() and subprocess.run([str(VENV_PYTHON), "-c", check]).returncode == 0):
            if VENV_PATH.exists():
                shutil.rmtree(VENV_PATH)
            ver = f"{REQUIRED_PYTHON[0]}.{REQUIRED_PYTHON[1]}"
            print(f"Creating Python {ver} virtual environment...")
            if sys.version_info[:2] == REQUIRED_PYTHON:
                venv.create(VENV_PATH, with_pip=True)
            else:
                if os.name == "nt":
                    subprocess.run(["py", "install", ver])
                    cmd = ["py", f"-{ver}"]
                else:
                    cmd = [f"python{ver}"]
                try:
                    subprocess.run([*cmd, "-m", "venv", str(VENV_PATH)], check=True)
                except (OSError, subprocess.CalledProcessError):
                    print(f"ERROR: Install Python {ver} and run again.")
                    sys.exit(1)

        sys.stdout.flush()
        sys.exit(subprocess.run([str(VENV_PYTHON), str(Path(__file__).resolve()), *sys.argv[1:]]).returncode)

    deps = {"ntcore": "pyntcore>=2026,<2027", "pynput": "pynput"}
    missing = [pkg for mod, pkg in deps.items() if importlib.util.find_spec(mod) is None]
    if missing:
        subprocess.run([sys.executable, "-m", "pip", "install", "--only-binary=pyntcore", *missing], check=True)


redirect_logs()
setup_venv()

from ntcore import PubSubOptions
from pynput import keyboard
from NetworkTableManager import NetworkTableClient

NT_OPTS = PubSubOptions(sendAll=True, periodic=0.02)

SPECIAL_KEYS = {
    "space": "space", "enter": "enter", "tab": "tab", "backspace": "backspace", "esc": "escape",
    "shift": "leftShift", "shift_r": "rightShift", "ctrl": "leftCtrl", "ctrl_r": "rightCtrl",
    "alt": "leftAlt", "alt_r": "rightAlt", "cmd": "leftMeta", "cmd_r": "rightMeta",
    "up": "up", "down": "down", "left": "left", "right": "right",
    "home": "home", "end": "end", "page_up": "pageUp", "page_down": "pageDown",
    "insert": "insert", "delete": "delete",
    "caps_lock": "capsLock", "num_lock": "numLock", "scroll_lock": "scrollLock",
    "print_screen": "printScreen", "pause": "pause", "menu": "menu",
    **{f"f{i}": f"f{i}" for i in range(1, 13)},
}
SPECIAL_MAP = {k: name for attr, name in SPECIAL_KEYS.items() if (k := getattr(keyboard.Key, attr, None)) is not None}

# (Win32 VK, macOS Carbon kVK, X11 keysym) with NumLock ON
NUMPAD_CODES = {
    "numpad0": (0x60, 0x52, 0xFFB0), "numpad1": (0x61, 0x53, 0xFFB1),
    "numpad2": (0x62, 0x54, 0xFFB2), "numpad3": (0x63, 0x55, 0xFFB3),
    "numpad4": (0x64, 0x56, 0xFFB4), "numpad5": (0x65, 0x57, 0xFFB5),
    "numpad6": (0x66, 0x58, 0xFFB6), "numpad7": (0x67, 0x59, 0xFFB7),
    "numpad8": (0x68, 0x5B, 0xFFB8), "numpad9": (0x69, 0x5C, 0xFFB9),
    "numpadMultiply": (0x6A, 0x43, 0xFFAA), "numpadAdd": (0x6B, 0x45, 0xFFAB),
    "numpadSubtract": (0x6D, 0x4E, 0xFFAD), "numpadDecimal": (0x6E, 0x41, 0xFFAE),
    "numpadDivide": (0x6F, 0x4B, 0xFFAF),
}
PLATFORM_IDX = {"win32": 0, "darwin": 1}.get(sys.platform, 2 if sys.platform.startswith("linux") else None)
NUMPAD_VK = {codes[PLATFORM_IDX]: name for name, codes in NUMPAD_CODES.items()} if PLATFORM_IDX is not None else {}

if sys.platform.startswith("linux"):
    try:
        from pynput.keyboard import _xorg
        if (keypad_keys := getattr(_xorg.Listener, "_KEYPAD_KEYS", None)) is not None:
            keypad_keys.update({vk: _xorg.KeyCode.from_vk(vk) for vk in NUMPAD_VK})
    except (ImportError, AttributeError):
        print("WARNING: Linux numpad mapping could not be configured.")

PUNCTUATION = {
    "`~": "grave", "-_": "minus", "=+": "equals", "[{": "leftBracket", "]}": "rightBracket",
    "\\|": "backslash", ";:": "semicolon", "'\"": "apostrophe", ",<": "comma", ".>": "period", "/?": "slash",
}
CHAR_MAP = {
    **{c: c for c in "abcdefghijklmnopqrstuvwxyz"},
    **dict(zip("0123456789", ("zero", "one", "two", "three", "four", "five", "six", "seven", "eight", "nine"))),
    **{ch: name for pair, name in PUNCTUATION.items() for ch in pair},
}
ALL_KEY_NAMES = list(dict.fromkeys((*CHAR_MAP.values(), *SPECIAL_KEYS.values(), *NUMPAD_CODES)))


def get_key_name(key) -> str | None:
    vk = getattr(key, "vk", None)
    if vk in NUMPAD_VK:
        return NUMPAD_VK[vk]
    if key in SPECIAL_MAP:
        return SPECIAL_MAP[key]
    char = getattr(key, "char", None)
    return CHAR_MAP.get(char.lower()) if char is not None else None


class SingleInstanceGuard:
    """Hands off ownership to newer launches and holds an OS lock until exit."""

    def __init__(self, instance_path: Path, lock_path: Path) -> None:
        self._instance = instance_path
        self._lock = lock_path
        self._token = uuid.uuid4().hex
        self._file = None

    def _read_token(self) -> str | None:
        try:
            return self._instance.read_text(encoding="utf-8").strip()
        except OSError:
            return None

    def _write_token(self, token: str) -> None:
        self._instance.parent.mkdir(parents=True, exist_ok=True)
        tmp = self._instance.with_name(f"{self._instance.name}.{os.getpid()}.{self._token[:8]}.tmp")
        try:
            tmp.write_text(token, encoding="utf-8")
            for attempt in range(5):
                try:
                    os.replace(tmp, self._instance)
                    return
                except PermissionError:
                    if attempt == 4:
                        raise
                    time.sleep(0.01)
        finally:
            tmp.unlink(missing_ok=True)

    def _try_lock(self) -> bool:
        self._lock.parent.mkdir(parents=True, exist_ok=True)
        f = open(self._lock, "a+b")
        try:
            if os.name == "nt":
                import msvcrt
                if os.fstat(f.fileno()).st_size == 0:
                    f.write(b"0")
                    f.flush()
                f.seek(0)
                msvcrt.locking(f.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            f.close()
            return False
        self._file = f
        return True

    def is_owner(self) -> bool:
        current = self._read_token()
        return current is None or current == self._token

    def acquire(self) -> bool:
        previous = self._read_token()
        self._write_token(self._token)
        deadline = time.monotonic() + HANDOFF_TIMEOUT
        while time.monotonic() < deadline:
            if not self.is_owner():
                return False
            if self._try_lock():
                if self.is_owner():
                    return True
                self.release()
                return False
            time.sleep(COOLDOWN)
        if previous is not None and self.is_owner():
            try:
                self._write_token(previous)
            except OSError:
                pass
        print("ERROR: Timed out waiting for previous instance to exit.")
        return False

    def release(self) -> None:
        if self._file is None:
            return
        try:
            if os.name == "nt":
                import msvcrt
                self._file.seek(0)
                msvcrt.locking(self._file.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                import fcntl
                fcntl.flock(self._file.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
        finally:
            self._file.close()
            self._file = None


def track_keyboard(client: NetworkTableClient, nt, guard: SingleInstanceGuard) -> None:
    def pub_bool(topic: str):
        return client.get_topic(topic).genericPublish("boolean", NT_OPTS)

    key_pubs = {name: pub_bool(KEYS_PREFIX + name) for name in ALL_KEY_NAMES}
    heartbeat_pub = pub_bool(HEARTBEAT_TOPIC)
    enabled_sub = nt.getBooleanTopic(ENABLED_TOPIC).subscribe(False)

    pressed: set[str] = set()
    listener: keyboard.Listener | None = None
    heartbeat = False
    was_connected = client.is_connected()
    listener_failed = False

    def stop_and_reset() -> None:
        nonlocal listener, heartbeat
        try:
            if listener is not None:
                listener.stop()
                listener.join()
        finally:
            listener = None
            heartbeat = False
            pressed.clear()
            for pub in key_pubs.values():
                pub.setBoolean(False)
            heartbeat_pub.setBoolean(False)
            if nt.isConnected():
                nt.flush()

    def on_event(key, is_pressed: bool) -> None:
        try:
            name = get_key_name(key)
            if name is None or is_pressed == (name in pressed):
                return
            (pressed.add if is_pressed else pressed.discard)(name)
            key_pubs[name].setBoolean(is_pressed)
            nt.flush()
            if PRINT_KEY_CHANGES:
                print(f"{name} {'pressed' if is_pressed else 'released'}")
        except Exception:
            traceback.print_exc()

    stop_and_reset()
    print(f"Published {len(key_pubs)} key topics. Waiting for keyboard to be enabled...")

    try:
        while guard.is_owner():
            if not client.is_connected():
                if was_connected:
                    print("NetworkTables disconnected.")
                    try:
                        stop_and_reset()
                    except Exception:
                        traceback.print_exc()
                    was_connected = False
                time.sleep(COOLDOWN)
                continue

            if not was_connected:
                print("NetworkTables reconnected.")
                stop_and_reset()
                was_connected = True

            if not enabled_sub.get():
                if listener is not None:
                    stop_and_reset()
                    print("Keyboard disabled.")
                listener_failed = False
            elif listener_failed:
                heartbeat = False
                heartbeat_pub.setBoolean(False)
                nt.flush()
            elif listener is None:
                listener = keyboard.Listener(
                    on_press=lambda k: on_event(k, True),
                    on_release=lambda k: on_event(k, False),
                )
                listener.start()
                print("Keyboard enabled.")
            elif not listener.is_alive():
                print("ERROR: Keyboard listener stopped. Disable and re-enable to retry.")
                listener_failed = True
                stop_and_reset()
            else:
                heartbeat = not heartbeat
                heartbeat_pub.setBoolean(heartbeat)
                nt.flush()

            time.sleep(COOLDOWN)
    finally:
        print("Stopping keyboard tracking...")
        stop_and_reset()


def main(ip: str) -> None:
    guard = SingleInstanceGuard(INSTANCE_FILE, LOCK_FILE)
    if not guard.acquire():
        return
    try:
        print(f"Connecting to {ip}...")
        client = NetworkTableClient(ip, CLIENT_NAME)
        try:
            nt = client.connect()
        except TimeoutError:
            print(f"Couldn't connect to {ip}.")
            return
        try:
            if guard.is_owner():
                track_keyboard(client, nt, guard)
        except KeyboardInterrupt:
            pass
        finally:
            client.terminate()
    finally:
        guard.release()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit("Missing IP address argument.")
    main(sys.argv[1])