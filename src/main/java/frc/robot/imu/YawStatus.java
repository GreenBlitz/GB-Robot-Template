package frc.robot.imu;

import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class YawStatus {

	// Threaded yaw has its own per-frame validity in the timestamp array.
	public boolean regularYawFresh = true;

}
