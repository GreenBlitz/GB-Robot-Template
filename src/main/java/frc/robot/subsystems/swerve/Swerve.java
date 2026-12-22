package frc.robot.subsystems.swerve;

import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.constants.MathConstants;
import frc.constants.field.Field;
import frc.robot.imu.IMUWrapper;
import frc.joysticks.SmartJoystick;
import frc.robot.poseestimator.OdometryData;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.robot.subsystems.GBSubsystem;
import frc.robot.subsystems.swerve.module.Modules;
import frc.robot.subsystems.swerve.states.DriveRelative;
import frc.robot.subsystems.swerve.states.LoopMode;
import frc.robot.subsystems.swerve.states.SwerveState;
import frc.robot.subsystems.swerve.states.SwerveStateHandler;
import frc.robot.subsystems.swerve.states.heading.HeadingControl;
import frc.robot.subsystems.swerve.states.heading.HeadingStabilizer;
import frc.utils.angle2d.Angle2d;
import frc.utils.auto.PathPlannerUtil;
import frc.utils.battery.BatteryUtil;
import frc.utils.pose.PoseUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import java.util.Optional;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;

public class Swerve extends GBSubsystem {

	private final SwerveConstants constants;
	private final double driveRadiusMeters;
	private final Modules modules;
	private final IMUWrapper imu;

	private final SwerveDriveKinematics kinematics;
	private final HeadingStabilizer headingStabilizer;
	private final SwerveCommandsBuilder commandsBuilder;
	private final SwerveStateHandler stateHandler;
	private final LoggedNetworkNumber calibrationVoltageTunable;

	private final OdometrySampleCollector odometryCollector = new OdometrySampleCollector();
	private OdometryData[] bufferedOdometry;
	private SwerveState currentState;
	private Supplier<Angle2d> headingSupplier;
	private ChassisPowers driversPowerInputs;

	public Swerve(SwerveConstants constants, Modules modules, IMUWrapper imu) {
		super(constants.logPath());
		this.currentState = new SwerveState(SwerveState.DEFAULT_DRIVE);
		this.driversPowerInputs = new ChassisPowers();

		this.constants = constants;
		this.driveRadiusMeters = SwerveMath.calculateDriveRadiusMeters(modules.getModulePositionsFromCenterMeters());
		this.modules = modules;
		this.imu = imu;

		this.kinematics = new SwerveDriveKinematics(modules.getModulePositionsFromCenterMeters());
		this.headingSupplier = () -> imu.getWrappedYaw().getValue();
		this.headingStabilizer = new HeadingStabilizer(this.constants);
		this.stateHandler = new SwerveStateHandler(this);
		this.commandsBuilder = new SwerveCommandsBuilder(this);

		if (modules.usesBufferedOdometry()) {
			imu.updateIMU();
			if (!imu.isEmpty() && imu.isConnected()) {
				odometryCollector.seedOrientation(imu.getLatestOrientation());
			}
		}
		this.calibrationVoltageTunable = new LoggedNetworkNumber("Tunable/SwerveDriveCalibrationVoltage", 0);
		update();
		setDefaultCommand(commandsBuilder.driveByDriversInputs(SwerveState.DEFAULT_DRIVE));
	}

	public String getLogPath() {
		return constants.logPath();
	}

	public Modules getModules() {
		return modules;
	}

	public SwerveDriveKinematics getKinematics() {
		return kinematics;
	}

	public SwerveCommandsBuilder getCommandsBuilder() {
		return commandsBuilder;
	}

	public SwerveConstants getConstants() {
		return constants;
	}

	public SwerveStateHandler getStateHandler() {
		return stateHandler;
	}

	public void configPathPlanner(Supplier<Pose2d> currentPoseSupplier, Consumer<Pose2d> resetPoseConsumer, RobotConfig robotConfig) {
		PathPlannerUtil.configPathPlanner(
			currentPoseSupplier,
			resetPoseConsumer,
			this::getRobotRelativeVelocity,
			(speeds) -> driveByState(speeds, SwerveState.DEFAULT_PATH_PLANNER),
			constants.pathPlannerHolonomicDriveController(),
			robotConfig,
			() -> !Field.isFieldConventionAlliance(),
			this
		);
	}

	public void setHeadingSupplier(Supplier<Angle2d> headingSupplier) {
		this.headingSupplier = headingSupplier;
	}

	public void setDriversPowerInputs(ChassisPowers powers) {
		this.driversPowerInputs = powers;
	}

	public void setHeading(Angle2d heading) {
		imu.setYaw(heading);
		imu.updateIMU();
		headingStabilizer.unlockTarget();
		headingStabilizer.setTargetHeading(heading);
	}

	protected void resetPIDControllers() {
		constants.xMetersPIDController().reset();
		constants.yMetersPIDController().reset();
		constants.rotationDegreesPIDController().reset();
	}

	public void update() {
		modules.updateInputs();

		currentState.log(constants.stateLogPath());

		ChassisSpeeds allianceRelativeSpeeds = getAllianceRelativeVelocity();
		Logger.recordOutput(constants.velocityLogPath() + "/Rotation", allianceRelativeSpeeds.omegaRadiansPerSecond);
		Logger.recordOutput(constants.velocityLogPath() + "/X", allianceRelativeSpeeds.vxMetersPerSecond);
		Logger.recordOutput(constants.velocityLogPath() + "/Y", allianceRelativeSpeeds.vyMetersPerSecond);
		Logger.recordOutput(constants.velocityLogPath() + "/Magnitude", SwerveMath.getDriveMagnitude(allianceRelativeSpeeds));

		if (modules.usesBufferedOdometry()) {
			bufferedOdometry = odometryCollector.collect(modules, imu);
			Logger.recordOutput(getLogPath() + "/InvalidOdometrySamples", odometryCollector.invalidCount());
			Logger.recordOutput(getLogPath() + "/OdometryYawStale", odometryCollector.staleYaw());
			Logger.recordOutput(getLogPath() + "/StaleYawSamples", odometryCollector.staleCount());
			Logger.recordOutput(getLogPath() + "/OdometryYawDegraded", isOdometryYawDegraded());
			Logger.recordOutput(getLogPath() + "/LastValidYawTimestamp", odometryCollector.lastYawTime());
		} else {
			bufferedOdometry = null;
		}
		Logger.recordOutput(getLogPath() + "/OdometrySamples", getNumberOfOdometrySamples());

		Logger.recordOutput(
			getLogPath() + "/isAccelerationDetectingCollision",
			PoseUtil.isAccelerationDetectingCollision(
				imu.getLatestAccelerationG().toTranslation2d(),
				WPILibPoseEstimatorConstants.MINIMUM_COLLISION_IMU_ACCELERATION_G
			)
		);
	}

	/** True when buffered wheel odometry has advanced a full cycle without a measured Pigeon heading. */
	public boolean isOdometryYawDegraded() {
		return bufferedOdometry != null && !imu.isEmpty() && odometryCollector.isYawDegraded();
	}

	public int getNumberOfOdometrySamples() {
		if (bufferedOdometry != null) {
			return bufferedOdometry.length;
		}
		return Math.min(imu.getYawSignal().asArray().length, modules.getNumberOfOdometrySamples());
	}

	public OdometryData[] getAllOdometryData() {
		if (bufferedOdometry != null) {
			return bufferedOdometry;
		}
		OdometryData[] odometryData = new OdometryData[getNumberOfOdometrySamples()];

		for (int i = 0; i < odometryData.length; i++) {
			odometryData[i] = new OdometryData(
				imu.getYawSignal().getTimestamps()[i],
				modules.getWheelPositions(i),
				modules.getCurrentStates(),
				imu.isEmpty() ? Optional.empty() : Optional.of(imu.getAllOrientations()[i]),
				imu.isEmpty() ? Optional.empty() : Optional.of(imu.getAllAccelerationsG()[i])
			);
		}

		return odometryData;
	}

	public double getDriveRadiusMeters() {
		return driveRadiusMeters;
	}

	public Angle2d getAbsoluteHeading() {
		double inputtedHeadingRadians = MathUtil.angleModulus(headingSupplier.get().getRadians());
		return Angle2d.fromRadians(inputtedHeadingRadians);
	}

	public Angle2d getAllianceRelativeHeading() {
		Angle2d currentHeading = headingSupplier.get();
		return Field.isFieldConventionAlliance() ? currentHeading : currentHeading.plus(MathConstants.COUNTER_CLOCKWISE_180DEG);
	}

	public ChassisSpeeds getRobotRelativeVelocity() {
		return kinematics.toChassisSpeeds(modules.getCurrentStates());
	}

	public ChassisSpeeds getAllianceRelativeVelocity() {
		return SwerveMath.robotToAllianceRelativeSpeeds(getRobotRelativeVelocity(), getAllianceRelativeHeading());
	}

	private ChassisSpeeds getDriveModeRelativeSpeeds(ChassisSpeeds speeds, SwerveState swerveState) {
		if (swerveState.getDriveRelative() == DriveRelative.ROBOT_RELATIVE) {
			return speeds;
		}
		return SwerveMath.allianceToRobotRelativeSpeeds(speeds, getAllianceRelativeHeading());
	}

	protected void moveToPoseByPID(Pose2d currentPose, Pose2d targetPose) {
		double xVelocityMetersPerSecond = constants.xMetersPIDController().calculate(currentPose.getX(), targetPose.getX());
		double yVelocityMetersPerSecond = constants.yMetersPIDController().calculate(currentPose.getY(), targetPose.getY());
		int direction = Field.isFieldConventionAlliance() ? 1 : -1;
		Angle2d angularVelocityPerSecond = Angle2d.fromDegrees(
			constants.rotationDegreesPIDController().calculate(currentPose.getRotation().getDegrees(), targetPose.getRotation().getDegrees())
		);

		ChassisSpeeds targetAllianceRelativeSpeeds = new ChassisSpeeds(
			xVelocityMetersPerSecond * direction,
			yVelocityMetersPerSecond * direction,
			angularVelocityPerSecond.getRadians()
		);
		driveByState(targetAllianceRelativeSpeeds, SwerveState.DEFAULT_DRIVE);
	}

	protected void turnToHeading(Angle2d targetHeading, SwerveState swerveState) {
		ChassisSpeeds targetSpeeds = new ChassisSpeeds(
			0,
			0,
			Angle2d
				.fromDegrees(constants.rotationDegreesPIDController().calculate(headingSupplier.get().getDegrees(), targetHeading.getDegrees()))
				.getRadians()
		);
		driveByState(targetSpeeds, swerveState);
	}

	protected void driveByDriversTargetsPowers(SwerveState swerveState) {
		driveByState(driversPowerInputs, swerveState);
	}

	protected void driveByState(ChassisPowers powers, SwerveState swerveState) {
		ChassisSpeeds speedsFromPowers = SwerveMath.powersToSpeeds(powers, constants);
		driveByState(speedsFromPowers, swerveState);
	}

	protected void driveByState(ChassisSpeeds speeds, SwerveState swerveState) {
		this.currentState = swerveState;

		speeds = stateHandler.applyAimAssistOnChassisSpeeds(speeds, swerveState);
		speeds = handleHeadingControl(speeds, swerveState);
		if (SwerveMath.isStill(speeds, SwerveConstants.DEADBANDS)) {
			modules.stop();
			return;
		}

		speeds = SwerveMath.factorSpeeds(speeds, swerveState.getDriveSpeed());
		speeds = SwerveMath.applyDeadband(speeds, SwerveConstants.DEADBANDS);
		speeds = getDriveModeRelativeSpeeds(speeds, swerveState);
		speeds = SwerveMath.discretize(speeds);

		applySpeeds(speeds, swerveState);
	}

	private ChassisSpeeds handleHeadingControl(ChassisSpeeds speeds, SwerveState swerveState) {
		if (swerveState.getHeadingControl() == HeadingControl.NONE) {
			return speeds;
		}

		if (Math.abs(speeds.omegaRadiansPerSecond) > SwerveConstants.DEADBANDS.getRotation().getRadians()) {
			headingStabilizer.unlockTarget();
			return speeds;
		}

		headingStabilizer.setTargetHeading(headingSupplier.get());
		headingStabilizer.lockTarget();
		return new ChassisSpeeds(
			speeds.vxMetersPerSecond,
			speeds.vyMetersPerSecond,
			headingStabilizer.calculatePIDOutput(headingSupplier.get()).getRadians()
		);
	}

	private void applySpeeds(ChassisSpeeds speeds, SwerveState swerveState) {
		SwerveModuleState[] swerveModuleStates = kinematics
			.toSwerveModuleStates(speeds, stateHandler.getRotationAxis(swerveState.getRotateAxis()));
		setTargetModuleStates(swerveModuleStates, swerveState.getLoopMode().isClosedLoop());
	}

	private void setTargetModuleStates(SwerveModuleState[] moduleStates, boolean isClosedLoop) {
		SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, constants.velocityAt12VoltsMetersPerSecond());
		modules.setTargetStates(moduleStates, isClosedLoop);
	}


	public boolean isAtHeading(Angle2d targetHeading, Angle2d tolerance, Angle2d velocityDeadbandAPS) {
		double headingDeltaDegrees = Math.abs(targetHeading.minus(headingSupplier.get()).moduloOneRotation().getDegrees());
		boolean isAtHeading = headingDeltaDegrees < tolerance.getDegrees();

		double angularVelocityRadiansPerSecond = getRobotRelativeVelocity().omegaRadiansPerSecond;
		boolean isStopping = Math.abs(angularVelocityRadiansPerSecond) < velocityDeadbandAPS.getRadians();

		return isAtHeading && isStopping;
	}

	public void applyCalibrationBindings(SmartJoystick joystick, Supplier<Pose2d> robotPoseSupplier) {
		// Calibrate steer ks with phoenix tuner x
		// Calibrate steer pid with phoenix tuner x

		// Let it rotate some rotations then output will be in log under Calibrations/.
		joystick.POV_DOWN.whileTrue(getCommandsBuilder().wheelRadiusCalibration());

		// ROBOT RELATIVE DRIVE - FOR IMU TEST
		joystick.POV_UP
			.whileTrue(commandsBuilder.driveByDriversInputs(SwerveState.DEFAULT_DRIVE.withDriveRelative(DriveRelative.ROBOT_RELATIVE)));

		// Test the swerve returns real velocities (measure distance and time in real life and compare to swerve velocity logs).
		// REMEMBER after drive calibrations use these for pid testing - Remove OPEN LOOP for that
		ChassisPowers slowCalibrationPowers = new ChassisPowers();
		slowCalibrationPowers.xPower = 0.2;
		joystick.POV_LEFT.whileTrue(
			getCommandsBuilder().driveByPowersWithSupplier(() -> slowCalibrationPowers, SwerveState.DEFAULT_DRIVE.withLoopMode(LoopMode.OPEN))
		);
		ChassisPowers fastCalibrationPowers = new ChassisPowers();
		fastCalibrationPowers.xPower = 0.5;
		joystick.POV_RIGHT.whileTrue(
			getCommandsBuilder().driveByPowersWithSupplier(() -> fastCalibrationPowers, SwerveState.DEFAULT_DRIVE.withLoopMode(LoopMode.OPEN))
		);

		// The sysid outputs will be logged to the "CTRE Signal Logger".
		// Use phoenix tuner x to extract the position, velocity, motorVoltage, state signals into wpilog.
		// Then enter the wpilog into wpilib sysid app and make sure you enter all info in the correct places.
		// (see wpilib sysid in google)
		joystick.START.onTrue(new InstantCommand(SignalLogger::start));
		joystick.Y.whileTrue(getCommandsBuilder().driveCalibration(true, SysIdRoutine.Direction.kForward));
		joystick.A.whileTrue(getCommandsBuilder().driveCalibration(true, SysIdRoutine.Direction.kReverse));
		joystick.X.whileTrue(getCommandsBuilder().driveCalibration(false, SysIdRoutine.Direction.kForward));
		joystick.B.whileTrue(getCommandsBuilder().driveCalibration(false, SysIdRoutine.Direction.kReverse));
		// MAKE SURE TO PRESS IT ON THE END OF THE SYSID ROUTINE SO YOU CAN READ THE DATA FROM SIGNAL LOGGER.
		joystick.L3.onTrue(new InstantCommand(SignalLogger::stop));

		// Remember to test the drive pid ff calib with the POVS commands

		// Rotational pid tests
		joystick.R1.whileTrue(getCommandsBuilder().turnToHeading(MathConstants.COUNTER_CLOCKWISE_180DEG));
		joystick.L1.whileTrue(getCommandsBuilder().turnToHeading(new Angle2d()));

		// Translation pid tests
		joystick.LEFT_TRIGGER.getAsButton()
			.onTrue(
				new DeferredCommand(
					() -> getCommandsBuilder()
						.moveToPoseByPID(robotPoseSupplier, robotPoseSupplier.get().plus(new Transform2d(1, 1, new Angle2d().toRotation2d()))),
					Set.of(this)
				)
			);
		joystick.RIGHT_TRIGGER.getAsButton()
			.onTrue(
				new DeferredCommand(
					() -> getCommandsBuilder()
						.moveToPoseByPID(robotPoseSupplier, robotPoseSupplier.get().plus(new Transform2d(-1, -1, new Angle2d().toRotation2d()))),
					Set.of(this)
				)
			);

		// max velocity at 12 volts (put a really high value in max vel and max rot vel for it to work)
		// after calibrating max vel at 12 volts use this to calibrate kS
		joystick.R3.whileTrue(new DeferredCommand(() -> getCommandsBuilder().driveByPowersWithSupplier(() -> {
			ChassisPowers powers = new ChassisPowers();
			powers.xPower = calibrationVoltageTunable.getAsDouble() / BatteryUtil.getCurrentVoltage();
			return powers;
		}, SwerveState.DEFAULT_DRIVE.withLoopMode(LoopMode.OPEN)), Set.of(this)));


		// max rotational velocity calibration
		joystick.BACK.whileTrue(new DeferredCommand(() -> getCommandsBuilder().drive(() -> {
			ChassisPowers powers = new ChassisPowers();
			powers.rotationalPower = 1;
			return powers;
		}), Set.of(this)));
	}

}
