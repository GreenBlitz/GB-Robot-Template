package frc.utils;

import edu.wpi.first.math.geometry.Rotation3d;
import frc.utils.angle2d.Angle2d;

public class Angle3d {

	private Angle2d roll;
	private Angle2d pitch;
	private Angle2d yaw;

	public Angle3d(Angle2d roll, Angle2d pitch, Angle2d yaw) {
		this.roll = roll;
		this.pitch = pitch;
		this.yaw = yaw;
	}

	public Angle3d(Angle2d[] angle2ds) {
		this.roll = angle2ds[0];
		this.pitch = angle2ds[1];
		this.yaw = angle2ds[2];
	}

	public Angle3d(Rotation3d rotation3d) {
		this.roll = Angle2d.fromRadians(rotation3d.getX());
		this.pitch = Angle2d.fromRadians(rotation3d.getY());
		this.yaw = Angle2d.fromRadians(rotation3d.getZ());
	}

	public void setRoll(Angle2d newRoll) {
		this.roll = newRoll;
	}

	public void setPitch(Angle2d newPitch) {
		this.pitch = newPitch;
	}

	public void setYaw(Angle2d newYaw) {
		this.yaw = newYaw;
	}

	public Angle2d getRoll() {
		return roll;
	}

	public Angle2d getPitch() {
		return pitch;
	}

	public Angle2d getYaw() {
		return yaw;
	}

	public Angle2d toRotation2d() {
		return yaw;
	}

}
