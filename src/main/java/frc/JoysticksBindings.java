package frc;

import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.controllers.joysticks.JoystickPort;
import frc.controllers.joysticks.SmartJoystick;
import frc.controllers.keyboard.SmartKeyboard;
import frc.robot.Robot;
import frc.robot.subsystems.swerve.ChassisPowers;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class JoysticksBindings {

	private static final SmartJoystick MAIN_JOYSTICK = new SmartJoystick(JoystickPort.MAIN);
	private static final SmartJoystick SECOND_JOYSTICK = new SmartJoystick(JoystickPort.SECOND);
	private static final SmartJoystick THIRD_JOYSTICK = new SmartJoystick(JoystickPort.THIRD);
	private static final SmartJoystick FOURTH_JOYSTICK = new SmartJoystick(JoystickPort.FOURTH);
	private static final SmartJoystick FIFTH_JOYSTICK = new SmartJoystick(JoystickPort.FIFTH);
	private static final SmartJoystick SIXTH_JOYSTICK = new SmartJoystick(JoystickPort.SIXTH);

	private static final SmartKeyboard KEYBOARD = new SmartKeyboard();
	private static final LoggedDashboardChooser<Boolean> KEYBOARD_DRIVING_CHOOSER = new LoggedDashboardChooser<>("KeyboardDriving");
	private static final BooleanPublisher KEYBOARD_ENABLED_PUBLISHER = NetworkTableInstance.getDefault()
		.getBooleanTopic("/Keyboard/enabled")
		.publish();

	private static final ChassisPowers chassisDriverInputs = new ChassisPowers();

	public static void configureBindings(Robot robot) {
		configureKeyboardDrivingChooser();
		robot.getSwerve().setDriversPowerInputs(chassisDriverInputs);

		mainJoystickButtons(robot);
		secondJoystickButtons(robot);
		thirdJoystickButtons(robot);
		fourthJoystickButtons(robot);
		fifthJoystickButtons(robot);
		sixthJoystickButtons(robot);
		mainKeyboardButtons(robot);
	}

	public static void updateChassisDriverInputs() {
		KEYBOARD.periodic();
		boolean keyboardDrivingEnabled = Boolean.TRUE.equals(KEYBOARD_DRIVING_CHOOSER.get());
		KEYBOARD_ENABLED_PUBLISHER.set(keyboardDrivingEnabled);

		if (MAIN_JOYSTICK.isUsable()) {
			chassisDriverInputs.xPower = MAIN_JOYSTICK.LEFT_Y.getValue();
			chassisDriverInputs.yPower = MAIN_JOYSTICK.LEFT_X.getValue();
			chassisDriverInputs.rotationalPower = MAIN_JOYSTICK.RIGHT_X.getValue();
		} else if (THIRD_JOYSTICK.isUsable()) {
			chassisDriverInputs.xPower = THIRD_JOYSTICK.LEFT_Y.getValue();
			chassisDriverInputs.yPower = THIRD_JOYSTICK.LEFT_X.getValue();
			chassisDriverInputs.rotationalPower = THIRD_JOYSTICK.RIGHT_X.getValue();
		} else if (KEYBOARD.isConnected() && keyboardDrivingEnabled) {
			chassisDriverInputs.xPower = KEYBOARD.getAxisValue(KEYBOARD.S, KEYBOARD.W);
			chassisDriverInputs.yPower = KEYBOARD.getAxisValue(KEYBOARD.D, KEYBOARD.A);
			chassisDriverInputs.rotationalPower = KEYBOARD.getAxisValue(KEYBOARD.E, KEYBOARD.Q);
		} else {
			chassisDriverInputs.xPower = 0;
			chassisDriverInputs.yPower = 0;
			chassisDriverInputs.rotationalPower = 0;
		}
	}

	private static void mainKeyboardButtons(Robot robot) {
		SmartKeyboard usedKeyboard = KEYBOARD;
	}

	private static void mainJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = MAIN_JOYSTICK;
		// bindings...
	}

	private static void secondJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = SECOND_JOYSTICK;
		// bindings...
	}

	private static void thirdJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = THIRD_JOYSTICK;
		// bindings...
	}

	private static void fourthJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = FOURTH_JOYSTICK;
		// bindings...
	}

	private static void fifthJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = FIFTH_JOYSTICK;
		// bindings...
	}

	private static void sixthJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = SIXTH_JOYSTICK;
		// bindings...
	}

	private static void configureKeyboardDrivingChooser() {
		KEYBOARD_DRIVING_CHOOSER.addDefaultOption("Disabled", false);
		KEYBOARD_DRIVING_CHOOSER.addOption("Enabled", true);
		KEYBOARD_ENABLED_PUBLISHER.set(false);
	}

}
