package frc.robot.subsystems.constants.magazine;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DigitalInput;
import frc.robot.IDs;
import frc.robot.Robot;
import frc.robot.RobotConstants;
import frc.robot.hardware.digitalinput.IDigitalInput;
import frc.robot.hardware.digitalinput.channeled.ChanneledDigitalInput;
import frc.robot.hardware.digitalinput.chooser.ChooserDigitalInput;
import frc.robot.subsystems.roller.RollerSimulationConstants;
import frc.robot.subsystems.roller.TalonFXRollerBuilder;
import frc.robot.subsystems.roller.RollerSimulationConstants;
import frc.robot.subsystems.roller.VelocityRoller;

public class MagazineConstant {

	public static final String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Magazine";

	public static final boolean IS_INVERTED = true;
	public static final int CURRENT_LIMIT = 60;

	public static final FeedbackConfigs FEEDBACK_CONFIGS = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOTS_CONFIG = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOTS_CONFIG = new Slot0Configs();

	static {
		FEEDBACK_CONFIGS.RotorToSensorRatio = 1;
		FEEDBACK_CONFIGS.SensorToMechanismRatio = 1;

		REAL_SLOTS_CONFIG.kP = 0.75;
		REAL_SLOTS_CONFIG.kI = 0;
		REAL_SLOTS_CONFIG.kD = 0;
		REAL_SLOTS_CONFIG.kG = 0;
		REAL_SLOTS_CONFIG.kS = 0.35;
		REAL_SLOTS_CONFIG.kV = 0.1234;
		REAL_SLOTS_CONFIG.kA = 0;

		SIMULATION_SLOTS_CONFIG.kP = 0;
		SIMULATION_SLOTS_CONFIG.kI = 0;
		SIMULATION_SLOTS_CONFIG.kD = 0;
		SIMULATION_SLOTS_CONFIG.kG = 0;
		SIMULATION_SLOTS_CONFIG.kS = 0;
		SIMULATION_SLOTS_CONFIG.kV = 0.52;
		SIMULATION_SLOTS_CONFIG.kA = 0;
	}

	public static final double MAGAZINE_BALL_SENSOR_DEBOUNCE_TIME = 0.15;
	public static final boolean SENSOR_INVERTED = true;

	public static final double MOMENT_OF_INERTIA = 0.001;

	public static VelocityRoller createMagazine() {
		return new TalonFXRollerBuilder().withInverted(IS_INVERTED)
			.withSimulationConstants(new RollerSimulationConstants(MOMENT_OF_INERTIA, RollerSimulationConstants.RollerType.SIMPLE))
			.withSupplyCurrentLimit(CURRENT_LIMIT)
			.withFeedbackConfigs(FEEDBACK_CONFIGS)
			.buildVelocityRoller(LOG_PATH, IDs.TalonFXIDs.MAGAZINE, REAL_SLOTS_CONFIG, SIMULATION_SLOTS_CONFIG);
	}

	public static IDigitalInput createMagazineBallSensor() {
		return Robot.ROBOT_TYPE.isReal()
			? new ChanneledDigitalInput(
				new DigitalInput(IDs.DigitalInputsIDs.MAGAZINE_BALL_SENSOR),
				new Debouncer(MAGAZINE_BALL_SENSOR_DEBOUNCE_TIME),
				SENSOR_INVERTED
			)
			: new ChooserDigitalInput("magazineBallSensor");
	}

}
