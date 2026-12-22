package frc;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.controllers.joysticks.JoystickPort;
import frc.controllers.joysticks.SmartJoystick;
import frc.controllers.keyboard.SmartKeyboard;
import frc.robot.Robot;
import frc.robot.subsystems.swerve.ChassisPowers;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

public class JoysticksBindings {

	private static final SmartJoystick MAIN_JOYSTICK = new SmartJoystick(JoystickPort.MAIN, true);
	private static final SmartJoystick SECOND_JOYSTICK = new SmartJoystick(JoystickPort.SECOND);
	private static final SmartJoystick THIRD_JOYSTICK = new SmartJoystick(JoystickPort.THIRD);
	private static final SmartJoystick FOURTH_JOYSTICK = new SmartJoystick(JoystickPort.FOURTH);
	private static final SmartJoystick FIFTH_JOYSTICK = new SmartJoystick(JoystickPort.FIFTH);
	private static final SmartJoystick SIXTH_JOYSTICK = new SmartJoystick(JoystickPort.SIXTH);

	private static final SmartKeyboard KEYBOARD = new SmartKeyboard();

	private static final SendableChooser<Boolean> KEYBOARD_DRIVING_CHOOSER = new SendableChooser<>();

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
	}

	public static void updateChassisDriverInputs() {
		if (MAIN_JOYSTICK.isUsable()) {
			chassisDriverInputs.xPower = MAIN_JOYSTICK.LEFT_Y.getValue();
			chassisDriverInputs.yPower = MAIN_JOYSTICK.LEFT_X.getValue();
			chassisDriverInputs.rotationalPower = MAIN_JOYSTICK.RIGHT_X.getValue();
		} else if (THIRD_JOYSTICK.isUsable()) {
			chassisDriverInputs.xPower = THIRD_JOYSTICK.LEFT_Y.getValue();
			chassisDriverInputs.yPower = THIRD_JOYSTICK.LEFT_X.getValue();
			chassisDriverInputs.rotationalPower = THIRD_JOYSTICK.RIGHT_X.getValue();
		} else if (KEYBOARD.isConnected() && KEYBOARD_DRIVING_CHOOSER.getSelected()) {
			chassisDriverInputs.xPower = KEYBOARD.getAxisValue(KEYBOARD.S, KEYBOARD.W);
			chassisDriverInputs.yPower = KEYBOARD.getAxisValue(KEYBOARD.A, KEYBOARD.D);
			chassisDriverInputs.rotationalPower = KEYBOARD.getAxisValue(KEYBOARD.Q, KEYBOARD.E);
		} else {
			chassisDriverInputs.xPower = 0;
			chassisDriverInputs.yPower = 0;
			chassisDriverInputs.rotationalPower = 0;
		}
	}

	private static void mainJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = MAIN_JOYSTICK;
		SmartKeyboard usedKeyboard = KEYBOARD;
		// bindings...
	}

	private static void secondJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = SECOND_JOYSTICK;
		SmartKeyboard usedKeyboard = KEYBOARD;
		// bindings...
	}

	private static void thirdJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = THIRD_JOYSTICK;
		SmartKeyboard usedKeyboard = KEYBOARD;
		// bindings...
	}

	private static void fourthJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = FOURTH_JOYSTICK;
		SmartKeyboard usedKeyboard = KEYBOARD;
		// bindings...
	}

	private static void fifthJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = FIFTH_JOYSTICK;
		SmartKeyboard usedKeyboard = KEYBOARD;
		// bindings...
	}

	private static void sixthJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = SIXTH_JOYSTICK;
		SmartKeyboard usedKeyboard = KEYBOARD;
		// bindings...
	}


	private static void configureKeyboardDrivingChooser() {
		KEYBOARD_DRIVING_CHOOSER.setDefaultOption("Disabled", false);
		KEYBOARD_DRIVING_CHOOSER.addOption("Enabled", true);
		SmartDashboard.putData("KeyboardDriving", KEYBOARD_DRIVING_CHOOSER);
	}

}
