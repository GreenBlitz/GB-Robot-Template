package frc.robot.vision.cameras.limelight.inputs;

import com.limelightvision.LimelightResults;
import frc.robot.vision.cameras.limelight.LimelightTarget2dValues;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class ColorDetectionInputs {

	public LimelightTarget2dValues target2dValues = new LimelightTarget2dValues();

	public RawTarget[] rawTargets = new RawTarget[0];

	public long frameIndex = -1;

	public void update(LimelightResults frame) {
		frameIndex = frame.frameIndex;
		target2dValues = LimelightTarget2dValues.fromFrame(frame);
		rawTargets = new RawTarget[frame.retroTargets.length];
		for (int i = 0; i < rawTargets.length; i++) {
			var target = frame.retroTargets[i];
			rawTargets[i] = new RawTarget(target.txDegreesNoCrosshair, target.tyDegreesNoCrosshair, target.targetAreaPercent);
		}
	}

	public record RawTarget(double txnc, double tync, double ta) {}

}
