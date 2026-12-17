package frc.robot.subsystems.swerve.module;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.hardware.interfaces.InputSignal;
import frc.robot.imu.IMUSignals;
import frc.robot.imu.IMUWrapper;
import frc.robot.imu.factories.SimulationIMUBuilder;
import frc.robot.poseestimator.OdometryData;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.factories.constants.SimulationSwerveConstants;
import frc.utils.calibration.sysid.SysIdCalibrator;
import frc.robot.hardware.empties.EmptyAngleEncoder;
import frc.robot.hardware.interfaces.ControllableMotor;
import frc.robot.hardware.phoenix6.signal.threaded.ReplaySignals;
import frc.robot.subsystems.swerve.module.extrainputs.DriveInputsAutoLogged;
import frc.robot.subsystems.swerve.module.records.DriveSignals;
import frc.robot.subsystems.swerve.module.records.EncoderSignals;
import frc.robot.subsystems.swerve.module.records.ModuleSpecificConstants;
import frc.robot.subsystems.swerve.module.records.SteerSignals;
import frc.utils.angle2d.Angle2d;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;

import java.lang.reflect.Proxy;

import static org.junit.jupiter.api.Assertions.*;

class BufferedDriveInputsTest {

	@Test
	void threadedAndRegularDriveInputsShareTheSameConversions() {
		var regular = new DriveInputsAutoLogged();
		regular.uncoupledPositions = new Angle2d[] {Angle2d.fromRotations(1), Angle2d.fromRotations(2)};
		regular.uncoupledVelocityAPS = Angle2d.fromRotations(3);
		regular.positionsMeters = new double[] {0.3, 0.6};
		regular.velocityMetersPerSecond = 0.9;
		var original = new LogTable(0);
		regular.toLog(original);

		var threaded = new BufferedDriveInputs();
		threaded.positionsMeters = new double[] {0.4, 0.8};
		threaded.fromLog(original);
		assertArrayEquals(regular.positionsMeters, threaded.positionsMeters);
		assertEquals(2, threaded.latestPosition.getRotations(), 1e-9);

		var bufferedLog = new LogTable(0);
		threaded.toLog(bufferedLog);
		var restored = new DriveInputsAutoLogged();
		restored.fromLog(bufferedLog);
		assertArrayEquals(regular.uncoupledPositions, restored.uncoupledPositions);
		assertEquals(regular.uncoupledVelocityAPS, restored.uncoupledVelocityAPS);
		assertArrayEquals(regular.positionsMeters, restored.positionsMeters);
		assertEquals(regular.velocityMetersPerSecond, restored.velocityMetersPerSecond);
	}

	@Test
	void replayRestoresLatestEvenWhenItIsNewerThanTheLastFrame() {
		BufferedDriveInputs live = new BufferedDriveInputs();
		live.uncoupledPositions = new Angle2d[] {Angle2d.fromRotations(2)};
		live.latestPosition = Angle2d.fromRotations(2.25);
		LogTable table = new LogTable(0);
		live.toLog(table);
		BufferedDriveInputs replay = new BufferedDriveInputs();
		replay.fromLog(table);
		assertEquals(2.25, replay.latestPosition.getRotations(), 1e-9);
		assertEquals(2, replay.uncoupledPositions[0].getRotations(), 1e-9);
	}

	@Test
	void oldLogsRestoreTheStartingSteerOffset() {
		LogTable table = new LogTable(0);
		table.put("UncoupledPositions", new Angle2d[] {Angle2d.fromRotations(2)});
		BufferedDriveInputs replay = new BufferedDriveInputs();
		replay.latestPosition = Angle2d.fromRotations(1.89044225);
		replay.uncoupledPositions = new Angle2d[] {replay.latestPosition};
		replay.fromLog(table);
		assertEquals(2, replay.latestPosition.getRotations(), 1e-9);
	}

	@Test
	void regularSignalsKeepMasterStartupTimestampAndCurrentStates() {
		HAL.initialize(500, 0);
		IMUSignals signals = SimulationIMUBuilder.buildSignals();
		IMUWrapper disconnected = new IMUWrapper(SimulationIMUBuilder.buildIMU("Test"), signals) {
			@Override
			public void updateIMU() {
				fail("Ordinary IMU must first update in Robot.periodic()");
			}

			@Override
			public boolean isEmpty() {
				return false;
			}

			@Override
			public boolean isConnected() {
				return false;
			}
		};
		signals.rollAngularVelocitySignal().getLatestTimedValue().setValue(Angle2d.fromRotations(3));
		Modules wheels = new Modules(
			"Test",
			module(signals.rollSignal(), signals.rollAngularVelocitySignal(), signals.pitchSignal(), 1),
			module(signals.rollSignal(), signals.rollAngularVelocitySignal(), signals.pitchSignal(), -1)
		);
		assertFalse(wheels.usesBufferedOdometry());
		Swerve swerve = new Swerve(SimulationSwerveConstants.getSwerveConstants("Test"), wheels, disconnected);
		try {
			assertEquals(0, disconnected.getLatestOrientation().getZ());
			signals.yawSignal().getLatestTimedValue().setValue(Angle2d.fromDegrees(60));
			signals.yawSignal().getLatestTimedValue().setTimestamp(8);
			swerve.update();
			assertEquals(1, swerve.getNumberOfOdometrySamples());
			OdometryData frame = swerve.getAllOdometryData()[0];
			assertEquals(8, frame.getTimestampSeconds());
			assertEquals(3, frame.getWheelStates()[0].speedMetersPerSecond, 1e-9);
			assertEquals(Math.PI / 3, frame.getIMUOrientation().orElseThrow().getZ(), 1e-9);
			assertTrue(frame.getIMU3DAccelerationG().isPresent());
			signals.yawSignal().getLatestTimedValue().setValue(Angle2d.fromDegrees(75));
			swerve.update();
			assertEquals(Math.toRadians(75), swerve.getAllOdometryData()[0].getIMUOrientation().orElseThrow().getZ(), 1e-9);
		} finally {
			CommandScheduler.getInstance().unregisterSubsystem(swerve);
		}
	}

	private static Module module(InputSignal<Angle2d> position, InputSignal<Angle2d> velocity, InputSignal<Angle2d> steer, double x) {
		var config = new SysIdCalibrator.SysIdConfigInfo(new SysIdRoutine.Config(), false);
		ControllableMotor motor = (ControllableMotor) Proxy.newProxyInstance(
			ControllableMotor.class.getClassLoader(), new Class<?>[] {ControllableMotor.class},
			(proxy, method, args) -> method.getName().equals("getSysidConfigInfo") ? config : null
		);
		return new Module(
			new ModuleSpecificConstants("Test", 1 / Math.PI, 0, new Angle2d(), new Translation2d(x, 1)),
			new EmptyAngleEncoder("Test"), new EncoderSignals(steer),
			motor, null, new SteerSignals(steer, steer, null, null),
			motor, null, new DriveSignals(position, velocity, null, null)
		);
	}

	@Test
	void scalarReplayUsesMasterWhileMixedHistoriesRejectIncompleteFrames() {
		var scalar = ReplaySignals.angle("Scalar", 1);
		LogTable table = new LogTable(0);
		table.put("Scalar", Angle2d.fromRotations(2));
		scalar.fromLog(table);
		Module regular = module(scalar, scalar, scalar, 1);
		assertFalse(regular.usesBufferedOdometry());
		assertEquals(1, regular.getNumberOfOdometrySamples());
		assertEquals(2, regular.getDrivePosition().getRotations(), 1e-9);

		var position = ReplaySignals.angle("Position", 1);
		Module incomplete = module(position, scalar, position, -1);
		assertTrue(incomplete.usesBufferedOdometry());
		assertFalse(incomplete.hasOdometryFrame(0, 1));
	}

	@Test
	void truncatedWheelHistoriesRetainTheOriginalBatchSize() {
		var position = ReplaySignals.angle("Drive", 1, 2, 3, 4, 5);
		var shortHistory = ReplaySignals.angle("Velocity", 1, 2, 3);
		Modules modules = new Modules("Test",
			module(shortHistory, shortHistory, shortHistory, 1),
			module(position, shortHistory, position, -1));
		assertEquals(3, modules.getNumberOfOdometrySamples());
		assertEquals(5, modules.getMaxOdometryFrameCount());
		var empty = ReplaySignals.angle("Empty");
		assertEquals(0, module(empty, empty, empty, 1).getMaxOdometryFrameCount());
	}

	@Test
	void shortVelocityHistoryCannotFabricateASecondState() {
		var position = ReplaySignals.angle("Drive", 1, 2);
		var steer = ReplaySignals.angle("Steer", 1, 2);
		var velocity = ReplaySignals.angle("Velocity", 1);
		Module module = module(position, velocity, steer, 1);
		assertTrue(module.usesBufferedOdometry());
		assertEquals(1, module.getNumberOfOdometrySamples());
		assertTrue(module.hasOdometryFrame(0, 1));
		assertFalse(module.hasOdometryFrame(1, 2));
	}
}
