package frc.robot.statemachine.shooterstatehandler;

import frc.utils.angle2d.Angle2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.arm.VelocityPositionArm;
import frc.robot.subsystems.constants.turret.TurretConstants;
import org.littletonrobotics.junction.Logger;

import java.util.function.Supplier;

public class TurretSafeMoveToPosition extends Command {

	private final VelocityPositionArm turret;
	private final String logPath;
	private final Supplier<Angle2d> targetPosition;
	private final Supplier<Angle2d> targetVelocity;

	public TurretSafeMoveToPosition(
		VelocityPositionArm turret,
		Supplier<Angle2d> targetPosition,
		Supplier<Angle2d> targetVelocity,
		String logPath
	) {
		this.turret = turret;
		this.targetPosition = targetPosition;
		this.targetVelocity = targetVelocity;
		this.logPath = logPath;
	}

	@Override
	public void execute() {
		Angle2d targetPosition = TurretCalculations.getWrappedTurretPosition(this.targetPosition.get());
		if (TurretCalculations.isTurretMoveLegal(targetPosition, turret.getPosition())) {
			Logger.recordOutput(logPath + "/IsTurretGoingToPosition", true);
		} else {
			targetPosition = turret.getPosition().getDegrees() < TurretConstants.RANGE_MIDDLE.getDegrees()
				? TurretConstants.BACKWARDS_SOFTWARE_LIMIT
				: TurretConstants.FORWARD_SOFTWARE_LIMIT;
			Logger.recordOutput(logPath + "/IsTurretGoingToPosition", false);
		}

		turret.setTargetPositionVelocity(targetPosition, targetVelocity.get());
	}

}
