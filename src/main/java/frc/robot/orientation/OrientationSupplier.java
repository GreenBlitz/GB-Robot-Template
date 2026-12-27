package frc.robot.orientation;

import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.hardware.interfaces.InputSignal;
import frc.utils.Filter;
import frc.utils.angle2d.Angle2d;

public interface OrientationSupplier {

	InputSignal<Angle2d> getYawSignal();

	Rotation3d getLatestOrientation();

	Rotation3d[] getAllOrientations();

	Filter isDataReliable();

	void setYaw(Angle2d yaw);

	void setOrientation(Rotation3d orientation);

	void update();

}
