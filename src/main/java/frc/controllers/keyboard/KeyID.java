package frc.controllers.keyboard;

import java.util.HashMap;
import java.util.Map;

public enum KeyID {

	A(0),
	B(1),
	C(2),
	D(3),
	E(4),
	F(5),
	G(6),
	H(7),
	I(8),
	J(9),
	K(10),
	L(11),
	M(12),
	N(13),
	O(14),
	P(15),
	Q(16),
	R(17),
	S(18),
	T(19),
	U(20),
	V(21),
	W(22),
	X(23),
	Y(24),
	Z(25),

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

	ESCAPE(500),
	ENTER(501),
	TAB(502),
	SPACE(503),
	BACKSPACE(504),
	PRINT_SCREEN(505),
	PAUSE(506),
	MENU(507),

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
	NUMPAD_DECIMAL(714);

	private static final Map<Integer, KeyID> ID_MAP = new HashMap<>();

	static {
		for (KeyID key : values()) {
			ID_MAP.put(key.id, key);
		}
	}

	private final int id;

	KeyID(int id) {
		this.id = id;
	}

	public int getId() {
		return id;
	}

	public static KeyID fromId(int id) {
		return ID_MAP.get(id);
	}

}
