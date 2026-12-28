package frc.robot.orientation;

import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.hardware.interfaces.InputSignal;
import frc.utils.Filter;
import frc.utils.angle2d.Angle2d;
import org.littletonrobotics.junction.Logger;

public class SuperDuperMegaOrientationSupplierFinalBoss implements OrientationSupplier {

	private final OrientationSupplier[] orientationSuppliers;
	private OrientationSupplier currentOrientationSupplier;
	private OrientationSource currentOrientationSource;

	public SuperDuperMegaOrientationSupplierFinalBoss(OrientationSupplier... orientationSuppliers) {
		this.orientationSuppliers = orientationSuppliers;
	}

	private OrientationSupplier getCurrentOrientationSupplier() {
		return currentOrientationSupplier;
	}

	@Override
	public InputSignal<Angle2d> getYawSignal() {
		return currentOrientationSupplier.getYawSignal();
	}

	@Override
	public Rotation3d getLatestOrientation() {
		return currentOrientationSupplier.getLatestOrientation();
	}

	@Override
	public Rotation3d[] getAllOrientations() {
		return currentOrientationSupplier.getAllOrientations();
	}

	@Override
	public Filter isDataReliable() {
		return currentOrientationSupplier.isDataReliable();
	}

	@Override
	public void setYaw(Angle2d yaw) {
		currentOrientationSupplier.setYaw(yaw);
	}

	@Override
	public void setOrientation(Rotation3d orientation) {
		currentOrientationSupplier.setOrientation(orientation);
	}

	private void updateOrientationSource() {
		int best = orientationSuppliers.length;
		for (int i = 0; i < orientationSuppliers.length; i++) {
			if (orientationSuppliers[i].isDataReliable().passesFilter() && i < best) {
				best = i;
			}
		}
		currentOrientationSource = OrientationSource.getSourceByIndex(best);
	}

	public void update() {
		updateOrientationSource();

		OrientationSupplier nextSupplier = orientationSuppliers[currentOrientationSource.getIndex()];
		if (currentOrientationSupplier != nextSupplier) {
			nextSupplier.setYaw(Angle2d.fromRotation2d(currentOrientationSupplier.getLatestOrientation().toRotation2d()));
		}
		this.currentOrientationSupplier = nextSupplier;

		Logger.recordOutput("Orientation/CurrentSource", currentOrientationSource);
	}

}
