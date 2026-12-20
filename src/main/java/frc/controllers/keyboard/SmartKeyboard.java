package frc.controllers.keyboard;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.Trigger;

import java.util.Collections;
import java.util.EnumMap;
import java.util.List;
import java.util.Map;

/**
 * A keyboard that is read over NetworkTables, used the same way as a joystick: keyboard.SPACE.onTrue(command). The key states are published by
 * KeyboardToNetworkTables.py. If that script stops, every key reads as released.
 */

public final class SmartKeyboard {

	private static final String DEFAULT_TABLE_NAME = "Keyboard";

	public final Trigger A, B, C, D, E, F, G, H, I, J, K, L, M, N, O, P, Q, R, S, T, U, V, W, X, Y, Z,

		ZERO, ONE, TWO, THREE, FOUR, FIVE, SIX, SEVEN, EIGHT, NINE,

		F1, F2, F3, F4, F5, F6, F7, F8, F9, F10, F11, F12,

		UP, DOWN, LEFT, RIGHT, HOME, END, PAGE_UP, PAGE_DOWN, INSERT, DELETE,

		LEFT_SHIFT, RIGHT_SHIFT, LEFT_CTRL, RIGHT_CTRL, LEFT_ALT, RIGHT_ALT, LEFT_META, RIGHT_META, CAPS_LOCK, NUM_LOCK, SCROLL_LOCK,

		ESCAPE, ENTER, TAB, SPACE, BACKSPACE, PRINT_SCREEN, PAUSE, MENU,

		GRAVE, MINUS, EQUALS, LEFT_BRACKET, RIGHT_BRACKET, BACKSLASH, SEMICOLON, APOSTROPHE, COMMA, PERIOD, SLASH,

		NUMPAD_0, NUMPAD_1, NUMPAD_2, NUMPAD_3, NUMPAD_4, NUMPAD_5, NUMPAD_6, NUMPAD_7, NUMPAD_8, NUMPAD_9, NUMPAD_DIVIDE, NUMPAD_MULTIPLY,
		NUMPAD_SUBTRACT, NUMPAD_ADD, NUMPAD_ENTER, NUMPAD_DECIMAL;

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

		this.A = getKey(KeyID.A);
		this.B = getKey(KeyID.B);
		this.C = getKey(KeyID.C);
		this.D = getKey(KeyID.D);
		this.E = getKey(KeyID.E);
		this.F = getKey(KeyID.F);
		this.G = getKey(KeyID.G);
		this.H = getKey(KeyID.H);
		this.I = getKey(KeyID.I);
		this.J = getKey(KeyID.J);
		this.K = getKey(KeyID.K);
		this.L = getKey(KeyID.L);
		this.M = getKey(KeyID.M);
		this.N = getKey(KeyID.N);
		this.O = getKey(KeyID.O);
		this.P = getKey(KeyID.P);
		this.Q = getKey(KeyID.Q);
		this.R = getKey(KeyID.R);
		this.S = getKey(KeyID.S);
		this.T = getKey(KeyID.T);
		this.U = getKey(KeyID.U);
		this.V = getKey(KeyID.V);
		this.W = getKey(KeyID.W);
		this.X = getKey(KeyID.X);
		this.Y = getKey(KeyID.Y);
		this.Z = getKey(KeyID.Z);

		this.ZERO = getKey(KeyID.ZERO);
		this.ONE = getKey(KeyID.ONE);
		this.TWO = getKey(KeyID.TWO);
		this.THREE = getKey(KeyID.THREE);
		this.FOUR = getKey(KeyID.FOUR);
		this.FIVE = getKey(KeyID.FIVE);
		this.SIX = getKey(KeyID.SIX);
		this.SEVEN = getKey(KeyID.SEVEN);
		this.EIGHT = getKey(KeyID.EIGHT);
		this.NINE = getKey(KeyID.NINE);

		this.F1 = getKey(KeyID.F1);
		this.F2 = getKey(KeyID.F2);
		this.F3 = getKey(KeyID.F3);
		this.F4 = getKey(KeyID.F4);
		this.F5 = getKey(KeyID.F5);
		this.F6 = getKey(KeyID.F6);
		this.F7 = getKey(KeyID.F7);
		this.F8 = getKey(KeyID.F8);
		this.F9 = getKey(KeyID.F9);
		this.F10 = getKey(KeyID.F10);
		this.F11 = getKey(KeyID.F11);
		this.F12 = getKey(KeyID.F12);

		this.UP = getKey(KeyID.UP);
		this.DOWN = getKey(KeyID.DOWN);
		this.LEFT = getKey(KeyID.LEFT);
		this.RIGHT = getKey(KeyID.RIGHT);
		this.HOME = getKey(KeyID.HOME);
		this.END = getKey(KeyID.END);
		this.PAGE_UP = getKey(KeyID.PAGE_UP);
		this.PAGE_DOWN = getKey(KeyID.PAGE_DOWN);
		this.INSERT = getKey(KeyID.INSERT);
		this.DELETE = getKey(KeyID.DELETE);

		this.LEFT_SHIFT = getKey(KeyID.LEFT_SHIFT);
		this.RIGHT_SHIFT = getKey(KeyID.RIGHT_SHIFT);
		this.LEFT_CTRL = getKey(KeyID.LEFT_CTRL);
		this.RIGHT_CTRL = getKey(KeyID.RIGHT_CTRL);
		this.LEFT_ALT = getKey(KeyID.LEFT_ALT);
		this.RIGHT_ALT = getKey(KeyID.RIGHT_ALT);
		this.LEFT_META = getKey(KeyID.LEFT_META);
		this.RIGHT_META = getKey(KeyID.RIGHT_META);
		this.CAPS_LOCK = getKey(KeyID.CAPS_LOCK);
		this.NUM_LOCK = getKey(KeyID.NUM_LOCK);
		this.SCROLL_LOCK = getKey(KeyID.SCROLL_LOCK);

		this.ESCAPE = getKey(KeyID.ESCAPE);
		this.ENTER = getKey(KeyID.ENTER);
		this.TAB = getKey(KeyID.TAB);
		this.SPACE = getKey(KeyID.SPACE);
		this.BACKSPACE = getKey(KeyID.BACKSPACE);
		this.PRINT_SCREEN = getKey(KeyID.PRINT_SCREEN);
		this.PAUSE = getKey(KeyID.PAUSE);
		this.MENU = getKey(KeyID.MENU);

		this.GRAVE = getKey(KeyID.GRAVE);
		this.MINUS = getKey(KeyID.MINUS);
		this.EQUALS = getKey(KeyID.EQUALS);
		this.LEFT_BRACKET = getKey(KeyID.LEFT_BRACKET);
		this.RIGHT_BRACKET = getKey(KeyID.RIGHT_BRACKET);
		this.BACKSLASH = getKey(KeyID.BACKSLASH);
		this.SEMICOLON = getKey(KeyID.SEMICOLON);
		this.APOSTROPHE = getKey(KeyID.APOSTROPHE);
		this.COMMA = getKey(KeyID.COMMA);
		this.PERIOD = getKey(KeyID.PERIOD);
		this.SLASH = getKey(KeyID.SLASH);

		this.NUMPAD_0 = getKey(KeyID.NUMPAD_0);
		this.NUMPAD_1 = getKey(KeyID.NUMPAD_1);
		this.NUMPAD_2 = getKey(KeyID.NUMPAD_2);
		this.NUMPAD_3 = getKey(KeyID.NUMPAD_3);
		this.NUMPAD_4 = getKey(KeyID.NUMPAD_4);
		this.NUMPAD_5 = getKey(KeyID.NUMPAD_5);
		this.NUMPAD_6 = getKey(KeyID.NUMPAD_6);
		this.NUMPAD_7 = getKey(KeyID.NUMPAD_7);
		this.NUMPAD_8 = getKey(KeyID.NUMPAD_8);
		this.NUMPAD_9 = getKey(KeyID.NUMPAD_9);
		this.NUMPAD_DIVIDE = getKey(KeyID.NUMPAD_DIVIDE);
		this.NUMPAD_MULTIPLY = getKey(KeyID.NUMPAD_MULTIPLY);
		this.NUMPAD_SUBTRACT = getKey(KeyID.NUMPAD_SUBTRACT);
		this.NUMPAD_ADD = getKey(KeyID.NUMPAD_ADD);
		this.NUMPAD_ENTER = getKey(KeyID.NUMPAD_ENTER);
		this.NUMPAD_DECIMAL = getKey(KeyID.NUMPAD_DECIMAL);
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

	/**
	 * A trigger that is true only while ALL of the given keys are held at the same time, for key combos: keyboard.getKeys(KeyID.LEFT_SHIFT,
	 * KeyID.A).onTrue(command).
	 */
	public Trigger getKeys(KeyID[] keys) {
		KeyID[] requiredKeys = keys.clone();
		return new Trigger(() -> {
			for (KeyID key : requiredKeys) {
				if (!isPressed(key)) {
					return false;
				}
			}
			return requiredKeys.length > 0;
		});
	}

	public Trigger onTrue(KeyID key, Command command) {
		return getKey(key).onTrue(command);
	}

	public Trigger whileTrue(KeyID key, Command command) {
		return getKey(key).whileTrue(command);
	}

}
