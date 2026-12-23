package frc;

import frc.joysticks.JoystickPort;
import frc.joysticks.SmartJoystick;
import frc.robot.Robot;
import frc.robot.subsystems.swerve.ChassisPowers;

public class JoysticksBindings {

	private static final SmartJoystick MAIN_JOYSTICK = new SmartJoystick(JoystickPort.MAIN, true);
	private static final SmartJoystick SECOND_JOYSTICK = new SmartJoystick(JoystickPort.SECOND);
	private static final SmartJoystick THIRD_JOYSTICK = new SmartJoystick(JoystickPort.THIRD);
	private static final SmartJoystick FOURTH_JOYSTICK = new SmartJoystick(JoystickPort.FOURTH);
	private static final SmartJoystick FIFTH_JOYSTICK = new SmartJoystick(JoystickPort.FIFTH);
	private static final SmartJoystick SIXTH_JOYSTICK = new SmartJoystick(JoystickPort.SIXTH);

	private static final ChassisPowers chassisDriverInputs = new ChassisPowers();

	public static void configureBindings(Robot robot) {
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
		} else {
			chassisDriverInputs.xPower = 0;
			chassisDriverInputs.yPower = 0;
			chassisDriverInputs.rotationalPower = 0;
		}
	}

	private static void mainJoystickButtons(Robot robot) {
		SmartJoystick usedJoystick = MAIN_JOYSTICK;
		// bindings...
		usedJoystick.X.onTrue(robot.getElevator().getCommandsBuilder().setVoltage(11));
		usedJoystick.A.onTrue(robot.getElevator().getCommandsBuilder().setTargetPositionMeters(0.7));
		usedJoystick.B.onTrue(robot.getElevator().getCommandsBuilder().setTargetPositionMeters(-0.5));
		usedJoystick.B.onTrue(robot.getElevator().getCommandsBuilder().setPower(0.9));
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


}
