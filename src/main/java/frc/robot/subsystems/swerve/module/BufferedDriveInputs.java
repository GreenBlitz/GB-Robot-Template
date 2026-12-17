package frc.robot.subsystems.swerve.module;

import frc.robot.subsystems.swerve.module.extrainputs.DriveInputsAutoLogged;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.LogTable;

/** Latest control feedback can advance beyond the last complete wheel frame. */
final class BufferedDriveInputs extends DriveInputsAutoLogged {

	Angle2d latestPosition = new Angle2d();

	@Override
	public void toLog(LogTable table) {
		super.toLog(table);
		table.put("LatestPosition", latestPosition);
	}

	@Override
	public void fromLog(LogTable table) {
		// Old logs have the uncoupled frames but no independent latest position.
		// Preserve any newer scalar movement while restoring the recorded steer reference.
		Angle2d lastComputed = lastPosition();
		super.fromLog(table);
		latestPosition = table.get("LatestPosition", lastPosition().plus(latestPosition.minus(lastComputed)));
	}

	private Angle2d lastPosition() {
		return uncoupledPositions.length == 0 ? latestPosition : uncoupledPositions[uncoupledPositions.length - 1];
	}

}
