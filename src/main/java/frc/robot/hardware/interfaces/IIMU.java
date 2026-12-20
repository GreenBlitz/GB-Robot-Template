package frc.robot.hardware.interfaces;

import frc.utils.angle2d.Angle2d;
import edu.wpi.first.math.geometry.Rotation3d;

public interface IIMU extends IDevice {

	void setYaw(Angle2d yaw);

	void setOrientation(Rotation3d orientation);

}
