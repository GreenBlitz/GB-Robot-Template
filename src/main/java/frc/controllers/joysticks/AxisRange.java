package frc.controllers.joysticks;

import edu.wpi.first.math.MathUtil;

public record AxisRange(double min, double max) {

	public static final AxisRange SIGNED = new AxisRange(-1, 1);
	public static final AxisRange UNSIGNED = new AxisRange(0, 1);

	public double convertTo(AxisRange target, double value) {
		double fraction = (value - min) / (max - min);
		return MathUtil.clamp(target.min + fraction * (target.max - target.min), target.min, target.max);
	}

	public double invert(double value) {
		return min + max - value;
	}

}
