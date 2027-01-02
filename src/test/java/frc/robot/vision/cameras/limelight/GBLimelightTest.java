package frc.robot.vision.cameras.limelight;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.Limelight;
import frc.robot.vision.cameras.limelight.inputs.LimelightHardwareInputsAutoLogged;
import frc.utils.angle2d.Angle2d;
import frc.utils.math.StandardDeviations2D;
import java.io.ByteArrayOutputStream;
import java.io.DataOutputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogTable;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTablesJNI;
import org.wpilib.networktables.RawPublisher;

class GBLimelightTest {

	private final GBLimelight camera = new GBLimelight("limelight-test", "Test", Pose3d.ZERO, LimelightPipeline.APRIL_TAG);
	private final RawPublisher publisher = NetworkTableInstance.getDefault().getTable(camera.getName())
		.getRawTopic("results_msgpack").publish("msgpack");

	@AfterEach
	void closeCamera() {
		publisher.close();
		camera.close();
	}

	@Test
	void pipelineUpdatesShareTheCapturedFrameEvenIfAnotherArrives() throws IOException {
		var samples = new ArrayList<Double>();
		camera.setMT1PoseFilter(LimelightFilters.megaTag1Filter(camera, timestamp -> {
			samples.add(timestamp);
			return Optional.of(Angle2d.fromDegrees(-179));
		}, () -> true, 0.1, Angle2d.fromDegrees(10)));
		camera.setMT1StdDevsCalculation(LimelightStdDevCalculations.getMT1StdDevsCalculation(
			camera, new StandardDeviations2D(0), new StandardDeviations2D(6), new StandardDeviations2D(1), new StandardDeviations2D(1)
		));
		camera.setMT2StdDevsCalculation(LimelightStdDevCalculations.getMT2StdDevsCalculation(
			camera, new StandardDeviations2D(1), new StandardDeviations2D(2)
		));

		long received = NetworkTablesJNI.now();
		publisher.set(tagFrame(12, 2, 45, true), received);
		camera.updateHardwareInputs();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		publisher.set(tagFrame(13, 3, 30, true));
		camera.updateMT1();
		camera.updateMT1();
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
		camera.updateMT2();

		var mt1 = camera.getIndependentRobotPose().orElseThrow();
		var mt2 = camera.getOrientationRequiringRobotPose().orElseThrow();
		assertEquals(12, camera.getFrameIndex());
		assertEquals(2, mt1.robotPose().getX());
		assertEquals(45, mt2.robotPose().getRotation().getDegrees(), 1e-9);
		assertEquals(received / 1e9 - 0.03, mt1.timestampSeconds(), 1e-9);
		assertEquals(mt1.timestampSeconds(), mt2.timestampSeconds());
		assertEquals(camera.getFrameTimestampSeconds(), mt1.timestampSeconds());
		assertEquals(7, mt1.stdDevs().xStandardDeviations());
		assertEquals(50, mt2.stdDevs().xStandardDeviations());
		assertEquals(mt1, camera.getIndependentRobotPose().orElseThrow());
		assertEquals(List.of(mt1.timestampSeconds()), samples);

		updatePoses();
		assertEquals(3, camera.getIndependentRobotPose().orElseThrow().robotPose().getX());
		updatePoses();
		assertTrue(camera.getNewFrame().isEmpty());
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
		publisher.set(tagFrame(13, 3, 30, true));
		updatePoses();
		assertFalse(camera.hasNewFrame());
		assertEquals(2, samples.size());
	}

	@Test
	void teamFiltersCheckFieldYawAndCalibrationForEachFrame() throws IOException {
		camera.setMT1PoseFilter(LimelightFilters.megaTag1Filter(
			camera, t -> Optional.of(Angle2d.fromDegrees(30)), () -> true, 0.1, Angle2d.fromDegrees(10)
		));
		camera.setMT2PoseFilter(LimelightFilters.megaTag2Filter(
			camera, t -> Optional.empty(), () -> true, 0.1, Angle2d.fromDegrees(10)
		));
		publisher.set(tagFrame(1, 2, 0, true));
		updatePoses();
		assertTrue(camera.hasNewFrame());
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());

		camera.setMT1PoseFilter(LimelightFilters.megaTag1Filter(
			camera, t -> Optional.of(Angle2d.fromDegrees(30)), () -> false, 0.1, Angle2d.fromDegrees(10)
		));
		publisher.set(tagFrame(2, 2, 45, true));
		updatePoses();
		assertTrue(camera.getIndependentRobotPose().isPresent());
		assertTrue(camera.getOrientationRequiringRobotPose().isPresent());

		publisher.set(tagFrame(3, -0.2, 45, true));
		updatePoses();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());

		publisher.set(tagFrame(4, 2, 45, false));
		updatePoses();
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		assertTrue(camera.getOrientationRequiringRobotPose().isEmpty());
	}

	@Test
	void staleFramesAndPipelineChangesCannotProducePoses() throws IOException {
		publisher.set(tagFrame(1, 2, 45, true), NetworkTablesJNI.now() - 1_000_000_000);
		updatePoses();
		assertFalse(camera.isConnected());
		assertFalse(camera.hasNewFrame());
		assertTrue(camera.getIndependentRobotPose().isEmpty());

		publisher.set(tagFrame(2, 2, 45, true));
		updatePoses();
		assertTrue(camera.getIndependentRobotPose().isPresent());
		camera.setPipeline(LimelightPipeline.NEURAL_DETECTION);
		assertTrue(camera.getIndependentRobotPose().isEmpty());
		publisher.set(tagFrame(3, 2, 45, true));
		camera.updateHardwareInputs();
		assertFalse(camera.hasNewFrame());
	}

	@Test
	void detectionFiltersSeeNativeTargetsAndDistinguishEmptyFromRepeatedFrames() throws IOException {
		var samples = new ArrayList<Double>();
		camera.setPipeline(LimelightPipeline.NEURAL_DETECTION);
		camera.setNeuralDetectionFilter(target -> {
			samples.add(target.confidence);
			return false;
		});
		var targets = List.of(Map.of("conf", 0.7, "tID", 14), Map.of("conf", 0.9, "tID", 42));
		publisher.set(pack(Map.of("fidx", 1, "pID", 1, "v", 1, "Detector", targets)));
		camera.updateHardwareInputs();
		camera.updateNeuralDetection();
		camera.updateNeuralDetection();
		assertEquals(42, camera.getNewFrame().orElseThrow().detectorTargets[1].trackId);
		camera.updateHardwareInputs();
		camera.updateNeuralDetection();
		assertTrue(camera.getNewFrame().isEmpty());
		assertEquals(List.of(0.7, 0.9), samples);

		publisher.set(pack(Map.of("fidx", 2, "pID", 1, "v", 0)));
		camera.updateHardwareInputs();
		camera.updateNeuralDetection();
		assertTrue(camera.hasNewFrame());
		assertEquals(0, camera.getRawDetections().length);

		camera.setPipeline(LimelightPipeline.COLOR_DETECTION);
		camera.setColorDetectionFilter(target -> {
			samples.add(target.targetAreaPercent);
			return false;
		});
		publisher.set(pack(Map.of("fidx", 3, "pID", 2, "v", 1, "Retro", List.of(Map.of("ta", 4.5)))));
		camera.updateHardwareInputs();
		camera.updateColorDetection();
		assertEquals(4.5, samples.getLast());
	}

	@Test
	void advantageKitKeepsTheFullFrameAndReceiveTimeTogether() throws IOException {
		var inputs = new LimelightHardwareInputsAutoLogged();
		inputs.rawFrame = tagFrame(12, 2, 45, true);
		inputs.receiveTimestampNanos = 10_000_000_000L;
		var table = new LogTable(1);
		inputs.toLog(table);
		var replay = new LimelightHardwareInputsAutoLogged();
		replay.fromLog(table);
		var frame = Limelight.decode(replay.rawFrame, replay.receiveTimestampNanos);
		assertEquals(12, frame.frameIndex);
		assertEquals(10, frame.receiveTimestampSeconds);
		assertTrue(frame.fiducialTargets[0].fielded);
		assertEquals(0.8, frame.fiducialTargets[0].ambiguity);
	}

	private void updatePoses() {
		camera.updateHardwareInputs();
		camera.updateMT1();
		camera.updateMT2();
	}

	private static byte[] tagFrame(int index, double x, double mt2Yaw, boolean fielded) throws IOException {
		var tag = Map.of("fID", 1, "fielded", fielded ? 1 : 0, "ambig", 0.8, "t6t_cs", List.of(3, 4, 0, 0, 0, 0));
		return pack(Map.of(
			"fidx", index, "pID", 0, "v", 1, "cl", 10, "tl", 20,
			"botpose_wpiblue", List.of(x, 3, 0, 0, 0, 179),
			"botpose_orb_wpiblue", List.of(x, 3, 0, 0, 0, mt2Yaw),
			"botpose_tagcount", 1, "botpose_avgdist", 5, "Fiducial", List.of(tag)
		));
	}

	// Small MessagePack fixtures for the real Limelight subscriber and decoder.
	private static byte[] pack(Object value) throws IOException {
		var bytes = new ByteArrayOutputStream();
		var out = new DataOutputStream(bytes);
		switch (value) {
			case Map<?, ?> map -> {
				out.writeByte(0x80 | map.size());
				for (var entry : map.entrySet()) {
					out.write(pack(entry.getKey()));
					out.write(pack(entry.getValue()));
				}
			}
			case List<?> list -> {
				out.writeByte(0x90 | list.size());
				for (var item : list) {
					out.write(pack(item));
				}
			}
			case String key -> {
				out.writeByte(0xa0 | key.length());
				out.writeBytes(key);
			}
			case Integer number -> {
				out.writeByte(0xd2);
				out.writeInt(number);
			}
			case Double number -> {
				out.writeByte(0xcb);
				out.writeDouble(number);
			}
			default -> throw new IllegalArgumentException();
		}
		return bytes.toByteArray();
	}

}
