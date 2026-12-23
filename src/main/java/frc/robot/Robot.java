// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.RobotManager;
import frc.robot.hardware.phoenix6.Phoenix6DeviceID;
import frc.robot.hardware.phoenix6.motors.TalonFXFollowerConfig;
import frc.robot.hardware.phoenix6.motors.TalonFXMotor;
import frc.robot.hardware.simulations.wpilib.SimpleMotorSimulation;
import frc.robot.imu.IMUWrapper;
import frc.robot.hardware.phoenix6.BusChain;
import frc.robot.poseestimator.IPoseEstimator;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorConstants;
import frc.robot.poseestimator.WPILibPoseEstimator.WPILibPoseEstimatorWrapper;
import frc.robot.subsystems.arm.TalonFXArmBuilder;
import frc.robot.subsystems.elevator.ElavtorSimulationConstants;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.TalonFXElavtorBuilder;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.factories.constants.SwerveConstantsFactory;
import frc.robot.imu.factories.IMUFactory;
import frc.robot.subsystems.swerve.factories.modules.ModulesFactory;
import frc.robot.vision.cameras.limelight.Limelight;
import frc.robot.vision.cameras.limelight.LimelightFilters;
import frc.robot.vision.cameras.limelight.LimelightStdDevCalculations;
import frc.utils.angle2d.Angle2d;
import frc.utils.auto.PathPlannerAutoWrapper;
import frc.utils.battery.BatteryUtil;
import frc.utils.brakestate.BrakeMode;
import frc.utils.brakestate.BrakeStateManager;

import java.util.List;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link RobotManager} periodic methods (other than the scheduler calls). Instead, the structure of the robot
 * (including subsystems, commands, and trigger mappings) should be declared here.
 */
public class Robot {

	public static final RobotType ROBOT_TYPE = RobotType.determineRobotType(false);

	private final Swerve swerve;
	private final IMUWrapper imu;
	private final IPoseEstimator poseEstimator;
	private final List<Limelight> limelights;
	public TalonFXElavtorBuilder builder = new TalonFXElavtorBuilder(new TalonFXConfiguration());
	public Elevator elevator;
	public Robot() {
		BatteryUtil.scheduleLimiter();
		TalonFXFollowerConfig config = new TalonFXFollowerConfig();
		config.followerIDs = new TalonFXFollowerConfig.TalonFXFollowerID[] {
				new TalonFXFollowerConfig.TalonFXFollowerID("testElevatorFollower", new Phoenix6DeviceID(13), MotorAlignmentValue.Aligned)
		};
		config.motorConfig = new TalonFXConfiguration();
		builder.setFollowerConfig(config);
		builder.setSimulationConstansts(new ElavtorSimulationConstants(
				DCMotor.getKrakenX60(1),
				10.0,
				5.0,
				0.0254,
				0.0,
				1.5,
				true,
				0.0,
				0.01,
				0.001, 0.001
		));
		Slot0Configs configs = new Slot0Configs();
		configs.withKP(10);
		configs.withKI(2);
		builder.Slot0Config(configs,configs);
		elevator = builder.buildElevator("testElavetor",new Phoenix6DeviceID(12));
		this.imu = IMUFactory.createIMUWrapper("IMU/");
		this.swerve = new Swerve(
			SwerveConstantsFactory.create(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve"),
			ModulesFactory.create(RobotConstants.SUBSYSTEM_LOGPATH_PREFIX + "/Swerve"),
			imu
		);
		BrakeStateManager.add(() -> swerve.getModules().setBrake(true), () -> swerve.getModules().setBrake(false));
		this.poseEstimator = new WPILibPoseEstimatorWrapper(
			WPILibPoseEstimatorConstants.WPILIB_POSEESTIMATOR_LOGPATH,
			swerve.getKinematics(),
			swerve.getModules().getWheelPositions(0),
			swerve.getModules().getCurrentStates(),
			imu.getLatestOrientation(),
			imu.getLatestAccelerationG(),
			imu.getWrappedYaw().getTimestamp()
		);

		this.limelights = List.of();
		limelights.forEach(
			limelight -> limelight.setMT1StdDevsCalculation(
				LimelightStdDevCalculations.getMT1StdDevsCalculation(
					limelight,
					RobotConstants.DEFAULT_TAG_DISTANCE_FACTORS,
					RobotConstants.DEFAULT_STD_DEV_FACTORS,
					RobotConstants.DEFAULT_VISIBLE_TAGS_EXPONENTS,
					RobotConstants.DEFAULT_STD_DEV_ADDITIONS
				)
			)
		);
		limelights
			.forEach(
				limelight -> limelight.setMT1PoseFilter(
					LimelightFilters.megaTag1Filter(
						limelight,
						timestamp -> poseEstimator.getEstimatedPoseAtTimestamp(timestamp)
							.map(pose -> Angle2d.fromRotation2d(pose.getRotation())),
						poseEstimator::isIMUOffsetCalibrated,
						LimelightFilters.DEFAULT_IN_FIELD_TOLERANCE_METERS,
						LimelightFilters.DEFAULT_YAW_AT_ANGLE_TOLERANCE
					)
				)
			);

		swerve.setHeadingSupplier(() -> Angle2d.fromRotation2d(poseEstimator.getEstimatedPose().getRotation()));

		configureBrakeStateChooser();
	}

	public void updateSubsystems() {
		swerve.update();
	}

	public void periodic() {
		BusChain.refreshAll();

		imu.updateIMU();
		updateSubsystems();
		poseEstimator.updateOdometry(swerve.getAllOdometryData());
		elevator.periodic();
		elevator.updateInputs();
		getLimelights().forEach(Limelight::updateHardwareInputs);
		getLimelights().forEach(Limelight::updateMT1);
		getLimelights().forEach(limelight -> limelight.getIndependentRobotPose().ifPresent(poseEstimator::updateVision));

		poseEstimator.log();

		BatteryUtil.logStatus();
		BusChain.logChainsStatuses();
		CommandScheduler.getInstance().run(); // Should be last
	}

	public IPoseEstimator getPoseEstimator() {
		return poseEstimator;
	}

	public Swerve getSwerve() {
		return swerve;
	}

	public List<Limelight> getLimelights() {
		return limelights;
	}

	public PathPlannerAutoWrapper getAutonomousCommand() {
		return new PathPlannerAutoWrapper();
	}

	private void configureBrakeStateChooser() {
		SendableChooser<BrakeMode> brakeStateChooser = new SendableChooser<>();
		brakeStateChooser.setDefaultOption("Coast", BrakeMode.COAST);
		brakeStateChooser.addOption("Brake", BrakeMode.BRAKE);
		SmartDashboard.putData("BrakeState", brakeStateChooser);
		brakeStateChooser.onChange(BrakeStateManager::setBrakeMode);
	}
	public Elevator getElevator(){
		return elevator;
	}

}
