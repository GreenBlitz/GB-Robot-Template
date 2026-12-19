package frc.constants;

import frc.utils.angle2d.Angle2d;

public class MathConstants {

	public static final Angle2d FULL_CIRCLE = Angle2d.fromRotations(1);

	public static final Angle2d CLOCKWISE_HALF_PI = Angle2d.fromRadians(-Math.PI / 2);

	public static final Angle2d CLOCKWISE_PI = Angle2d.fromRadians(-Math.PI);

	public static final Angle2d CLOCKWISE_90DEG = CLOCKWISE_HALF_PI;

	public static final Angle2d CLOCKWISE_180DEG = CLOCKWISE_PI;

	public static final Angle2d COUNTER_CLOCKWISE_HALF_PI = Angle2d.fromRadians(Math.PI / 2);

	public static final Angle2d COUNTER_CLOCKWISE_PI = Angle2d.fromRadians(Math.PI);

	public static final Angle2d COUNTER_CLOCKWISE_90DEG = COUNTER_CLOCKWISE_HALF_PI;

	public static final Angle2d COUNTER_CLOCKWISE_180DEG = COUNTER_CLOCKWISE_PI;

	public static final Angle2d EIGHTH_CIRCLE = Angle2d.fromRotations(0.125);

	public static final Angle2d ZERO_DEGREES = new Angle2d();

	public static final double MAXIMUM_NEGLIGIBLE_VECTOR_NORM = 1e-6;

}
