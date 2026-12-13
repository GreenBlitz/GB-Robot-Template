package frc.controllers.keyboard;

import java.util.HashMap;
import java.util.Map;

public enum KeyID {

	// Letters
	A(1),
	B(2),
	C(3),
	D(4),
	E(5),
	F(6),
	G(7),
	H(8),
	I(9),
	J(10),
	K(11),
	L(12),
	M(13),
	N(14),
	O(15),
	P(16),
	Q(17),
	R(18),
	S(19),
	T(20),
	U(21),
	V(22),
	W(23),
	X(24),
	Y(25),
	Z(26),

	// Number row
	ZERO(100),
	ONE(101),
	TWO(102),
	THREE(103),
	FOUR(104),
	FIVE(105),
	SIX(106),
	SEVEN(107),
	EIGHT(108),
	NINE(109),

	// Function keys
	F1(200),
	F2(201),
	F3(202),
	F4(203),
	F5(204),
	F6(205),
	F7(206),
	F8(207),
	F9(208),
	F10(209),
	F11(210),
	F12(211),

	// Arrows and navigation
	UP(300),
	DOWN(301),
	LEFT(302),
	RIGHT(303),
	HOME(304),
	END(305),
	PAGE_UP(306),
	PAGE_DOWN(307),
	INSERT(308),
	DELETE(309),

	// Modifiers and lock keys
	LEFT_SHIFT(400),
	RIGHT_SHIFT(401),
	LEFT_CTRL(402),
	RIGHT_CTRL(403),
	LEFT_ALT(404),
	RIGHT_ALT(405),
	LEFT_META(406), // Windows / Command / Super
	RIGHT_META(407),
	CAPS_LOCK(408),
	NUM_LOCK(409),
	SCROLL_LOCK(410),

	// Whitespace and control keys
	ESCAPE(500),
	ENTER(501),
	TAB(502),
	SPACE(503),
	BACKSPACE(504),
	PRINT_SCREEN(505),
	PAUSE(506),
	MENU(507),

	// Punctuation
	GRAVE(600), // ` ~
	MINUS(601), // - _
	EQUALS(602), // = +
	LEFT_BRACKET(603), // [ {
	RIGHT_BRACKET(604), // ] }
	BACKSLASH(605), // \ |
	SEMICOLON(606), // ; :
	APOSTROPHE(607), // ' "
	COMMA(608), // , <
	PERIOD(609), // . >
	SLASH(610), // / ?

	// Numpad
	NUMPAD_0(700),
	NUMPAD_1(701),
	NUMPAD_2(702),
	NUMPAD_3(703),
	NUMPAD_4(704),
	NUMPAD_5(705),
	NUMPAD_6(706),
	NUMPAD_7(707),
	NUMPAD_8(708),
	NUMPAD_9(709),
	NUMPAD_DIVIDE(710),
	NUMPAD_MULTIPLY(711),
	NUMPAD_SUBTRACT(712),
	NUMPAD_ADD(713),
	NUMPAD_ENTER(714),
	NUMPAD_DECIMAL(715);

	private static final Map<Integer, KeyID> BY_ID = new HashMap<>();

	static {
		for (KeyID key : values()) {
			BY_ID.put(key.id, key);
		}
	}

	private final int id;

	KeyID(int id) {
		this.id = id;
	}

	public int getId() {
		return id;
	}

	/** Returns the KeyID with the given id, or null if none exists. */
	public static KeyID fromId(int id) {
		return BY_ID.get(id);
	}

}
