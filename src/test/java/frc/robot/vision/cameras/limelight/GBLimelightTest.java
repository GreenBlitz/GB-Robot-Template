package frc.robot.vision.cameras.limelight;

import static org.junit.jupiter.api.Assertions.*;

import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import frc.robot.vision.cameras.limelight.inputs.ColorDetectionInputsAutoLogged;
import frc.robot.vision.cameras.limelight.inputs.LimelightHardwareInputsAutoLogged;
import frc.robot.vision.cameras.limelight.inputs.MTInputsAutoLogged;
import frc.robot.vision.cameras.limelight.inputs.NeuralDetectionInputsAutoLogged;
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
	void gettersUseTheCachedFrameUntilTheNextHardwareUpdate() throws IOException {
		publisher.set(tagFrame(12, 2, 45, true));
		camera.updateHardwareInputs();
		var frame = camera.getNewFrame().orElseThrow();
		publisher.set(pack(Map.of("fidx", 13, "pID", 0, "v", 0, "cl", 3)));

		assertEquals(LimelightPipeline.APRIL_TAG, camera.getPipeline());
		assertEquals(0, camera.getCurrentPipelineIndex());
		assertTrue(camera.hasTarget());
		assertEquals(1, camera.getTargetCount());
		assertEquals(frame.targetDistanceMeters, camera.getTargetDistanceMeters());
		assertEquals(10, camera.getCaptureLatencyMillis());
		assertEquals(20, camera.getTargetingLatencyMillis());
		assertEquals(frame.focusMetric, camera.getFocusMetric());
		assertSame(frame.hardware, camera.getHardwareData());
		assertSame(frame.imu, camera.getIMUData());
		assertSame(frame.intrinsics, camera.getCameraIntrinsics());

		camera.updateHardwareInputs();
		assertTrue(camera.hasNewFrame());
		assertFalse(camera.hasTarget());
		assertEquals(0, camera.getTargetCount());
		assertTrue(Double.isNaN(camera.getTargetDistanceMeters()));
		assertEquals(3, camera.getCaptureLatencyMillis());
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
		inputs.connected = true;
		inputs.temperatureCelsius = 48.5;
		inputs.rawFrame = tagFrame(12, 2, 45, true);
		inputs.receiveTimestampNanos = 10_000_000_000L;
		var table = new LogTable(1);
		inputs.toLog(table);
		var replay = new LimelightHardwareInputsAutoLogged();
		replay.fromLog(table);
		assertTrue(replay.connected);
		assertEquals(48.5, replay.temperatureCelsius);
		assertArrayEquals(inputs.rawFrame, replay.rawFrame);
		assertEquals(inputs.receiveTimestampNanos, replay.receiveTimestampNanos);
		var frame = Limelight.decode(replay.rawFrame, replay.receiveTimestampNanos);
		assertEquals(12, frame.frameIndex);
		assertEquals(10, frame.receiveTimestampSeconds);
		assertTrue(frame.fiducialTargets[0].fielded);
		assertEquals(0.8, frame.fiducialTargets[0].ambiguity);
	}

	@Test
	void megaTagDiagnosticsRoundTripThroughTheInputLog() {
		var estimate = new PoseEstimate();
		estimate.rejectionFlags = 3;
		estimate.fieldedTagCount = 2;
		estimate.reportedStdDevs = new double[] {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
		var inputs = new MTInputsAutoLogged();
		inputs.update(new LimelightResults(), estimate);
		var table = new LogTable(1);
		inputs.toLog(table);

		var replay = new MTInputsAutoLogged();
		replay.fromLog(table);
		assertEquals(estimate.rejectionFlags, replay.rejectionFlags);
		assertEquals(estimate.fieldedTagCount, replay.fieldedTagCount);
		assertArrayEquals(estimate.reportedStdDevs, replay.reportedStdDevs);
	}

	@Test
	void originalTargetArrayRetainsCameraReportedGeometry() {
		var values = LimelightTarget2dValues.fromArray(new double[] {1, 1, 20, 10, 5, 6, 7, 8, 9, 3, 2, 1, 30, 10, 27, 22, -35});
		assertEquals(30, values.targetLongSidePixels());
		assertEquals(10, values.targetShortSidePixels());
		assertEquals(27, values.targetHorizontalExtentPixels());
		assertEquals(22, values.targetVerticalExtentPixels());
		assertEquals(-35, values.targetSkew().getDegrees(), 1e-9);
		assertFalse(LimelightTarget2dValues.fromArray(new double[0]).isValid());
	}

	@Test
	void megaTagLogsUseTheTagMatchingTheFrameOffsets() throws IOException {
		var tags = List.of(
			Map.of("fID", 1, "fielded", 1, "tx", -8, "t6t_cs", List.of(1, 0, 0, 0, 0, 0)),
			Map.of("fID", 2, "fielded", 1, "tx", 5, "t6t_cs", List.of(3, 4, 0, 0, 0, 0))
		);
		publisher.set(pack(Map.of(
			"fidx", 8, "pID", 0, "v", 1, "tx", 5, "Fiducial", tags, "botpose_tagcount", 2,
			"botpose_avgdist", 3, "botpose_avgarea", 0.4,
			"botpose_wpiblue", List.of(2, 3, 0, 0, 0, 10), "botpose_orb_wpiblue", List.of(2, 3, 0, 0, 0, 20)
		)));
		updatePoses();
		assertEquals(2, camera.getTarget2dValues().targetID());
		assertEquals(5, camera.getMT1PrimaryTagPoseInCameraSpace().getTranslation().getNorm());
		assertEquals(camera.getMT1PrimaryTagPoseInCameraSpace(), camera.getMT2PrimaryTagPoseInCameraSpace());

		for (var estimate : List.of(camera.getMT1RawData(), camera.getMT2RawData())) {
			var table = new LogTable(1);
			var inputs = new MTInputsAutoLogged();
			inputs.update(camera.getNewFrame().orElseThrow(), estimate);
			inputs.toLog(table);
			var logged = new MTInputsAutoLogged();
			logged.fromLog(table);
			assertEquals(8, logged.frameIndex);
			assertEquals(estimate.pose, logged.mtRawData.pose());
			assertEquals(estimate.timestampSeconds, logged.mtRawData.timestampSeconds());
			assertEquals(estimate.latencyMillis, logged.mtRawData.latency());
			assertEquals(estimate.tagSpanMeters, logged.mtRawData.tagSpan());
			assertEquals(estimate.avgTagDistanceMeters, logged.mtRawData.avgTagDist());
			assertEquals(estimate.avgTagAreaPercent, logged.mtRawData.avgTagArea());
			assertEquals(estimate.isMT2(), logged.mtRawData.isMegaTag2());
			assertEquals(2, logged.mtRawData.tagCount());
			assertEquals(2, logged.rawFiducials[1].id());
			assertEquals(camera.getMT1PrimaryTagPoseInCameraSpace(), logged.primaryTagPoseInCameraSpace);
		}
	}

	@Test
	void neuralLogsKeepCornersAndDeriveRotatedBoxFromTheSameFrame() throws IOException {
		var points = List.of(List.of(0, 6), List.of(8, 0), List.of(11, 4), List.of(3, 10));
		var target = Map.of("classID", 2, "class", "ball", "conf", 0.8, "tID", 9, "pts", points);
		camera.setPipeline(LimelightPipeline.NEURAL_DETECTION);
		camera.setNeuralDetectionFilter(t -> false);
		publisher.set(pack(Map.of("fidx", 5, "pID", 1, "v", 1, "Detector", List.of(target))));
		camera.updateHardwareInputs();
		publisher.set(pack(Map.of("fidx", 6, "pID", 1, "v", 0)));
		camera.updateNeuralDetection();
		var inputs = new NeuralDetectionInputsAutoLogged();
		inputs.update(camera.getNewFrame().orElseThrow());
		var table = new LogTable(1);
		inputs.toLog(table);
		var logged = new NeuralDetectionInputsAutoLogged();
		logged.fromLog(table);
		assertEquals(5, logged.frameIndex);
		assertEquals(11, logged.rawDetections[0].corner2_X());
		assertEquals(2, logged.rawDetections[0].classId());
		assertEquals(0.8, logged.confidences[0]);
		assertEquals(9, logged.trackIds[0]);
		assertEquals("ball", logged.classNames[0]);
		var box = logged.target2dValues;
		assertTrue(table.get("HasTargetGeometry", false));
		assertEquals(10, box.targetLongSidePixels(), 1e-9);
		assertEquals(5, box.targetShortSidePixels(), 1e-9);
		assertEquals(11, box.targetHorizontalExtentPixels());
		assertEquals(10, box.targetVerticalExtentPixels());
		assertEquals(-36.8698976, box.targetSkew().getDegrees(), 1e-6);

		camera.updateHardwareInputs();
		camera.updateNeuralDetection();
		inputs.update(camera.getNewFrame().orElseThrow());
		inputs.toLog(table);
		logged.fromLog(table);
		assertEquals(0, logged.rawDetections.length);
		assertFalse(logged.target2dValues.isValid());
		assertFalse(table.get("HasTargetGeometry", true));
	}

	@Test
	void colorLogsRetainOffsetsEvenWithoutUsableCorners() throws IOException {
		var target = Map.of("tx_nocross", 3, "ty_nocross", -4, "ta", 2, "pts", List.of(List.of(0), List.of(1, 2), List.of(3, 4)));
		var frame = Limelight.decode(pack(Map.of("fidx", 7, "pID", 2, "v", 1, "Retro", List.of(target))));
		var inputs = new ColorDetectionInputsAutoLogged();
		inputs.update(frame);
		var table = new LogTable(1);
		inputs.toLog(table);
		var logged = new ColorDetectionInputsAutoLogged();
		logged.fromLog(table);
		assertEquals(7, logged.frameIndex);
		assertTrue(logged.target2dValues.isValid());
		assertFalse(logged.target2dValues.hasTargetGeometry());
		assertEquals(3, logged.rawTargets[0].txnc());
		assertEquals(-4, logged.rawTargets[0].tync());
		assertEquals(2, logged.rawTargets[0].ta());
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
