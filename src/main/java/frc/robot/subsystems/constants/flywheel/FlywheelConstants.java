package frc.robot.subsystems.constants.flywheel;


import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.IDs;
import frc.robot.RobotConstants;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.subsystems.roller.RollerSimulationConstants;
import frc.robot.subsystems.roller.TalonFXRollerBuilder;
import frc.robot.subsystems.roller.VelocityRoller;
import frc.utils.angle2d.Angle2d;

public class FlywheelConstants {

	public static final String LOG_PATH = RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/FlyWheel";

	public static final boolean IS_MASTER_INVERTED = false;
	public static final boolean IS_FOLLOWER_INVERTED = true;

	public final static SysIdRoutine.Config SYSID = new SysIdRoutine.Config(
		Units.Volts.of(1).per(Units.Second),
		Units.Volts.of(7),
		null,
		state -> SignalLogger.writeString(LOG_PATH + "/state", state.toString())
	);

	public static final FeedbackConfigs FEEDBACK_CONFIGS = new FeedbackConfigs();
	public static final Slot0Configs REAL_SLOT = new Slot0Configs();
	public static final Slot0Configs SIMULATION_SLOT = new Slot0Configs();
	public static final TalonFXFollowerConfig FOLLOWER_CONFIG = new TalonFXFollowerConfig();

	static {
		FEEDBACK_CONFIGS.SensorToMechanismRatio = 0.6428;

		REAL_SLOT.kP = 0.3;
		REAL_SLOT.kI = 0;
		REAL_SLOT.kD = 0;
		REAL_SLOT.kV = 0.0735;
		REAL_SLOT.kA = 0.012081;
		REAL_SLOT.kS = 0.24;

		SIMULATION_SLOT.kP = 0.4;
		SIMULATION_SLOT.kI = 0;
		SIMULATION_SLOT.kD = 0;
		SIMULATION_SLOT.kV = 0.1385;
		SIMULATION_SLOT.kA = 0;
		SIMULATION_SLOT.kS = 0;

		FOLLOWER_CONFIG.motorConfig.MotorOutput.Inverted = IS_FOLLOWER_INVERTED
			? InvertedValue.Clockwise_Positive
			: InvertedValue.CounterClockwise_Positive;
		;
		FOLLOWER_CONFIG.motorConfig.Feedback.SensorToMechanismRatio = 0.6428;
		FOLLOWER_CONFIG.motorConfig.CurrentLimits.StatorCurrentLimit = FlywheelConstants.CURRENT_LIMIT;
		FOLLOWER_CONFIG.motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
		FOLLOWER_CONFIG.motorConfig.CurrentLimits.SupplyCurrentLimit = FlywheelConstants.CURRENT_LIMIT;
		FOLLOWER_CONFIG.motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;

		FOLLOWER_CONFIG.followerIDs = new TalonFXFollowerConfig.TalonFXFollowerID[] {
			new TalonFXFollowerConfig.TalonFXFollowerID("flyWheelFollower", IDs.TalonFXIDs.FLYWHEEL_FOLLOWER, MotorAlignmentValue.Opposed)};
	}

	public static final double MOMENT_OF_INERTIA = 0.01;
	public static final int CURRENT_LIMIT = 80;

	public static final Angle2d FLYWHEEL_ACCELERATION_THRESHOLD_FOR_SHOT = Angle2d.fromRotations(-105);

	public static VelocityRoller createFlyWheel() {
		return new TalonFXRollerBuilder().withFeedbackConfigs(FEEDBACK_CONFIGS)
			.withSupplyCurrentLimit(CURRENT_LIMIT)
			.withTalonFXFollowerConfig(FOLLOWER_CONFIG)
			.withSimulationConstants(new RollerSimulationConstants(MOMENT_OF_INERTIA, RollerSimulationConstants.RollerType.FLYWHEEL))
			.withInverted(IS_MASTER_INVERTED)
			.withSysIdRoutineConfig(SYSID)
			.buildVelocityRoller(LOG_PATH, IDs.TalonFXIDs.FLYWHEEL, REAL_SLOT, SIMULATION_SLOT);
	}

}
