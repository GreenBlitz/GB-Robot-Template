package frc.robot.hardware.interfaces;

import frc.utils.angle2d.Angle2d;

public interface IIMU extends IDevice {

	void setYaw(Angle2d yaw);

	default boolean hasFreshYaw(InputSignal<Angle2d> yaw) {
		return true;
	}

}
