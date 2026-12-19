package frc.robot.statemachine.shooterstatehandler;

import edu.wpi.first.math.MathUtil;
import frc.utils.angle2d.Angle2d;
import frc.robot.subsystems.constants.turret.TurretConstants;
import frc.utils.math.ToleranceMath;

public class TurretCalculations {

	public static Angle2d getRangeEdge(Angle2d angle, Angle2d tolerance) {
		return getWrappedTurretPosition(Angle2d.fromDegrees(angle.getDegrees() + tolerance.getDegrees()));
	}

	public static boolean isTurretMoveLegal(Angle2d targetRobotRelative, Angle2d position) {
		boolean isTargetInMaxRange = !(targetRobotRelative.getDegrees() > TurretConstants.SCREW_MAX_RANGE_EDGE.getDegrees()
			&& position.getDegrees() < TurretConstants.SCREW_MIN_RANGE_EDGE.getDegrees());

		boolean isTargetInMinRange = !(targetRobotRelative.getDegrees() < TurretConstants.SCREW_MIN_RANGE_EDGE.getDegrees()
			&& position.getDegrees() > TurretConstants.SCREW_MAX_RANGE_EDGE.getDegrees());

		boolean isTargetBehindSoftwareLimits = ToleranceMath.isInRange(
			targetRobotRelative.getDegrees(),
			TurretConstants.BACKWARDS_SOFTWARE_LIMIT.getDegrees(),
			TurretConstants.FORWARD_SOFTWARE_LIMIT.getDegrees()
		);

		return isTargetInMaxRange && isTargetInMinRange && isTargetBehindSoftwareLimits;
	}

	public static Angle2d getWrappedTurretPosition(Angle2d position) {
		return Angle2d.fromRadians(
			MathUtil.inputModulus(position.getRadians(), TurretConstants.MIN_POSITION.getRadians(), TurretConstants.MAX_POSITION.getRadians())
		);
	}

}
