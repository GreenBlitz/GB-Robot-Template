package frc.robot.subsystems.moduleAlon;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.*;
import frc.joysticks.Axis;
import frc.joysticks.SmartJoystick;
import frc.utils.battery.BatteryUtil;
import org.littletonrobotics.junction.Logger;

import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;

public class ModuleCommandsBuilder {

	private final ModuleAlon moduleAlon;
	private SmartJoystick defaultJoystick;
	private final String logPath;

	public ModuleCommandsBuilder(ModuleAlon moduleAlon, String logPath) {
		this.logPath = logPath;
		this.moduleAlon = moduleAlon;
		moduleAlon.setDefaultCommand(new InstantCommand(() -> moduleAlon.stop(), moduleAlon));
		linearSetPower = (power) -> {
			moduleAlon.linearPower(power * moduleAlon.getState().powerMultiplier);
		};
		steerToPosition = (position) -> {
			moduleAlon.steerToPosition(position);
		};
	}

	public Command stopCommand() {
		return new RunCommand(() -> {
			moduleAlon.stop();
		}, moduleAlon).withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
	}

	public Command slowModeCommand() {
		return new FunctionalCommand(() -> {}, () -> {
			moduleAlon.setState(ModuleAlon.State.SLOW);
		}, (b) -> {
			moduleAlon.setState(ModuleAlon.State.NORMAL);
		}, () -> false);
	}

	public void setDefaultJoystick(SmartJoystick defaultJoystick) {
		this.defaultJoystick = defaultJoystick;
	}

	private final Consumer<Double> linearSetPower;
	private final Consumer<Rotation2d> steerToPosition;


	public Command driveWithStick(Supplier<Double> xAxis, Supplier<Double> yAxis, boolean withLinearFlipping) {
		return new RunCommand(() -> {
			ModuleAlonMath.driveSwerve(steerToPosition, linearSetPower, xAxis, yAxis, withLinearFlipping, moduleAlon::getSteerPosition);
			Logger.recordOutput("axis/x", xAxis.get());
			Logger.recordOutput("axis/y", yAxis.get());
			Logger.recordOutput("axis/angle", Rotation2d.fromRadians(Math.atan2(yAxis.get(), xAxis.get())));
		}, moduleAlon).withInterruptBehavior(Command.InterruptionBehavior.kCancelIncoming);
	}

	public Command driveWithLeftStick() {
		return driveWithLeftStick(defaultJoystick);
	}

	public Command driveWithRightStick() {
		return driveWithRightStick(defaultJoystick);
	}

	public Command driveWithLeftStick(SmartJoystick joystick) {
		return driveWithStick(() -> joystick.getAxisValue(Axis.LEFT_X), () -> joystick.getAxisValue(Axis.LEFT_Y), true);
	}

	public Command driveWithRightStick(SmartJoystick joystick) {
		return driveWithStick(() -> joystick.getAxisValue(Axis.RIGHT_X), () -> joystick.getAxisValue(Axis.RIGHT_Y), true);
	}

	public InstantCommand setNeutralMode(boolean brake) {
		return new InstantCommand(() -> {
			moduleAlon.setLinearNeutral(brake);
			moduleAlon.setSteerNeutral(brake);
		}, moduleAlon);
	}

	public RunCommand manualDriveCommand(Supplier<Double> power) {
		return new RunCommand(() -> {
			linearSetPower.accept(power.get());
			Logger.recordOutput(logPath + "/shouldPower", power.get() * BatteryUtil.DEFAULT_VOLTAGE);
		}, moduleAlon);
	}

	public void linearWithStickValue(SmartJoystick joystick, Axis axis) {
		moduleAlon.linearPower(joystick.getAxisValue(axis));
	}

	public static final double constantPower = 0.5;
	public static double steerToleranceDegrees = 10;

	public Command driveDistanceCommand(Rotation2d drive, Rotation2d angle) {
		FunctionalCommand steerToPosition = new FunctionalCommand(() -> moduleAlon.stop(), () -> {
			moduleAlon.steerToPosition(angle);
		}, (isInterrupted) -> {
			moduleAlon.stop();
		}, () -> MathUtil.isNear(angle.getDegrees(), moduleAlon.getSteerPosition().getDegrees(), steerToleranceDegrees), moduleAlon);

		Command driveToPosition = new DriveToPositionCommand(drive, moduleAlon);
		return new SequentialCommandGroup(steerToPosition, driveToPosition);
	}

	private static class DriveToPositionCommand extends Command {

		private Rotation2d originalPos;
		private final Rotation2d turns;
		private final ModuleAlon moduleAlon;

		public DriveToPositionCommand(Rotation2d turns, ModuleAlon moduleAlon) {
			this.turns = turns;
			this.moduleAlon = moduleAlon;
			this.addRequirements(moduleAlon);
		}

		@Override
		public void initialize() {
			originalPos = moduleAlon.getLinearPosition();
		}

		@Override
		public void execute() {
			moduleAlon.linearPower(constantPower * signOfTurns());
		}

		@Override
		public void end(boolean interrupted) {
			moduleAlon.stop();
		}

		@Override
		public boolean isFinished() {
			return moduleAlon.getLinearPosition().minus(turns).minus(originalPos).times(signOfTurns()).getRadians() > 0;
		}

		private int signOfTurns() {
			return (int) Math.signum(turns.getRadians());
		}

	}

	public RunCommand comboCommand() {
		return new RunCommand(() -> {
			moduleAlon.linearPower(1);
		});
	}

	public Command printArmOpening() {
		return new InstantCommand(() -> {
			System.out.println("opening arm");
		});
	}

	public Command fullyCircleDrive() {
		SequentialCommandGroup command = new SequentialCommandGroup(
			driveDistanceCommand(Rotation2d.fromRotations(2), Rotation2d.fromDegrees(0)),
			driveDistanceCommand(Rotation2d.fromRotations(2), Rotation2d.fromDegrees(90)),
			driveDistanceCommand(Rotation2d.fromRotations(2), Rotation2d.fromDegrees(180)),
			new ParallelCommandGroup(printArmOpening(), driveDistanceCommand(Rotation2d.fromRotations(2), Rotation2d.fromDegrees(-90)))
		);
		command.addRequirements(moduleAlon);
		return command;
	}

	public DeferredCommand realTimeChoice(Supplier<Boolean> shouldLeft) {
		return new DeferredCommand(() -> {
			return shouldLeft.get()
				? driveDistanceCommand(Rotation2d.fromDegrees(0), Rotation2d.fromDegrees(90))
				: driveDistanceCommand(Rotation2d.fromDegrees(0), Rotation2d.fromDegrees(-90));
		}, Set.of(moduleAlon));
	}

	public static final int loggityMouthCycles = 40;
	public static final int loggityRadius = 60;
	public static final double loggitySmileLowerMult = 1;
	public static final double loggitySmileUpperMult = 0.75;
	public static final int loggityEyeWidth = 10;
	public static final double loggityEyeMult = 1.25;
	public static final int loggityEyeDist = 17;
	public static final int loggityEyeRaise = 10;
	public static final int loggityStretch = 5;

	public static Command loggity() {
		return new Command() {

			static {
				Logger.recordOutput("Loggity", 0.0);
			}
			private int cycle;
			private Double[] logVals;
			int arrPtr;

			@Override
			public void initialize() {
				cycle = -loggityRadius*loggityStretch;
				arrPtr = -1;
				logVals = new Double[9];
			}
			@Override
			public void execute() {
				writeToArr(logVals,cycle/loggityStretch);
				arrPtr=(arrPtr+1)%9;
				boolean skipNan = false;
				//for (;logVals[arrPtr]==null;arrPtr=(arrPtr+1));
				boolean stop = false;
				while (!stop){
					if (logVals[arrPtr]==null){
						skipNan = true;
						arrPtr=(arrPtr+1)%9;
					} else if (Double.isNaN(logVals[arrPtr])&&skipNan){
						skipNan= false;
						arrPtr=(arrPtr+1)%9;
					} else {
						stop=true;
					}
				}
				Logger.recordOutput("LoggityArr/ptr",arrPtr);
				Logger.recordOutput("Loggity",logVals[arrPtr].doubleValue());
				for (int idx=0; idx<logVals.length; idx++){
					if (logVals[idx]!=null) {
						Logger.recordOutput("LoggityArr/" + idx, logVals[idx]);
					}
				}
				cycle++;
			}
			public static void writeToArr(Double[] arr, int cycle){
				arr[0] = logOutputFace(cycle,true);
				arr[1] = logOutputMouth(cycle,true);
				arr[2] = null;
				arr[3] = logOutputMouth(cycle,false);
				arr[4] = logOutputEyes(cycle, true);
				arr[5] = null;
				arr[6] = logOutputEyes(cycle, false);
				arr[7] = logOutputFace(cycle,false);
				arr[8] = null;
				for (int i=0; i<arr.length; i++){
					if (arr[i]==null){
						arr[i]=Double.NaN;
					} else if (Double.isNaN(arr[i])){
						arr[i] = null;
					}
				}
			}

			@Override
			public void end(boolean isInterrupted) {}

			@Override
			public boolean isFinished() {
				return cycle > loggityRadius*loggityStretch;
			}

			private static double logOutputMouth(int cycle, boolean down) {
				double op1 = -1 * Math.sqrt(loggityMouthCycles * loggityMouthCycles - cycle * cycle - Double.MIN_VALUE) * loggitySmileLowerMult;
				double op2 = -1 * Math.sqrt(loggityMouthCycles * loggityMouthCycles - cycle * cycle - Double.MIN_VALUE) * loggitySmileUpperMult;
				return down? op1 : op2;
			}

			private static double logOutputEyes1(int cycle, boolean down) {
				return (down ? -1 : 1) * Math.sqrt(loggityEyeWidth * loggityEyeWidth - cycle * cycle) * loggityEyeMult
					+ loggityEyeRaise;
			}

			private static double logOutputEyes(int cycle, boolean down){
				return Double.isNaN(logOutputEyes1(cycle + loggityEyeDist,down))
						? logOutputEyes1(cycle - loggityEyeDist,down)
						: logOutputEyes1(cycle + loggityEyeDist,down);
			}



			private static double logOutputFace(int cycle, boolean down) {
				return (down ? -1 : 1) * Math.sqrt(loggityRadius * loggityRadius - cycle * cycle);
			}

		};
	}

}
